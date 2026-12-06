using Robots.Commands;
using System.Text.RegularExpressions;
using static System.Math;

namespace Robots;

/// <summary>
/// Generates Yaskawa INFORM (.JBI) jobs with every position stored in pulses.
/// Supports MOVJ, MOVL and MOVC (three targets per arc: start, via, end) for a single robot, a single tool and no external axes.
/// </summary>
sealed partial class YaskawaPostProcessor : IPostProcessor
{
    public CommandFormatter Commands => YaskawaCommandFormatter.Instance;

    public void Validate(Program program, IReadOnlyList<ProgramTarget> targets)
    {
        // Circular motions are supported (MOVC), process motions are not.
        PostProcessorUtil.RejectProcessMotions(program, targets);
    }

    public List<List<List<string>>> GetCode(RobotSystem system, Program program)
    {
        if (system is not SystemYaskawa yaskawa)
            throw new ArgumentException("The Yaskawa post processor requires a Yaskawa robot system.", nameof(system));

        PostInstance instance = new(yaskawa, program);
        return instance.Code;
    }

    public void Save(IProgram program, string folder) => YaskawaProgramFile.Save(program, folder);

    // Controller speed units: MOVL and MOVC use cm/min, the plugin uses mm/s.
    const double MmPerSecondToCmPerMinute = 6.0;

    [GeneratedRegex(@"_(\d+)$")]
    private static partial Regex ToolNumberSuffix();

    class PostInstance
    {
        readonly SystemYaskawa _system;
        readonly Program _program;
        readonly List<int[]> _positions = [];
        readonly List<string> _instructions = [];

        public List<List<List<string>>> Code { get; }

        public PostInstance(SystemYaskawa system, Program program)
        {
            _system = system;
            _program = program;

            PostProcessorUtil.RejectMultiRobot(program, system, "Yaskawa");
            PostProcessorUtil.RejectExternalAxes(program, system, "Yaskawa");
            PostProcessorUtil.RejectMultiFile(program, "Yaskawa");
            PostProcessorUtil.RejectDeclarations(program, "Yaskawa");

            if (program.Errors.Count > 0)
            {
                Code = [[[]]];
                return;
            }

            int tool = 0;

            try
            {
                tool = ToolNumber();
                BuildMotions();
            }
            catch (Exception e) when (e is InvalidOperationException or OverflowException or ArgumentException)
            {
                program.AddError(e.Message);
            }

            Code = [[Job(tool)]];
        }

        List<string> Job(int tool)
        {
            List<string> code =
            [
                "/JOB",
                $"//NAME {_program.Name}",
                "//POS",
                $"///NPOS {_positions.Count},0,0,0,0,0",
                $"///TOOL {tool}",
                "///POSTYPE PULSE",
                "///PULSE"
            ];

            for (int i = 0; i < _positions.Count; i++)
                code.Add($"{Reference(i)}={string.Join(",", _positions[i])}");

            code.Add("//INST");
            code.Add($"///DATE {DateTime.Now:yyyy/MM/dd HH:mm}");
            code.Add("///ATTR SC,RW");
            code.Add("///GROUP1 RB1");
            code.Add("NOP");

            PostProcessorUtil.AddInitCommands(code, _program);
            code.AddRange(_instructions);

            code.Add("END");
            return code;
        }

        // A circular motion is three consecutive targets (start, via, end), written as three MOVC lines.
        // The controller moves linearly to the first MOVC point before it starts the arc.
        // Every point has its own position, even when two points are identical.
        void BuildMotions()
        {
            ProgramTarget? arcStart = null;

            for (int j = 0; j < _program.Targets.Count; j++)
            {
                var programTarget = _program.Targets[j].ProgramTargets[0];
                var target = programTarget.Target;

                PostProcessorUtil.AddTargetCommands(_instructions, _program, programTarget, true);

                int position = AddPosition(Pulses(programTarget));

                // On an arc, only the end point carries the PL.
                string pl = target is CartesianTarget { Motion: Motions.Circular, ArcPoint: not ArcPoints.End }
                    ? ""
                    : PrecisionLevel(programTarget, isLast: j == _program.Targets.Count - 1);

                if (programTarget.IsCircular)
                {
                    _instructions.Add($"MOVC {Reference(position)} {LinearSpeed(target)}{pl}");
                }
                else
                {
                    _instructions.Add(programTarget.IsJointMotion
                        ? $"MOVJ {Reference(position)} {JointSpeed(programTarget)}{pl}"
                        : $"MOVL {Reference(position)} {LinearSpeed(target)}{pl}");
                }

                // Commands that run after the start of an arc are written after its end, not between the MOVC lines.
                if (target is CartesianTarget { Motion: Motions.Circular, ArcPoint: ArcPoints.Start })
                {
                    arcStart = programTarget;
                    continue;
                }

                PostProcessorUtil.AddTargetCommands(_instructions, _program, programTarget, false);

                if (target is CartesianTarget { Motion: Motions.Circular, ArcPoint: ArcPoints.End } && arcStart is not null)
                {
                    PostProcessorUtil.AddTargetCommands(_instructions, _program, arcStart, false);
                    arcStart = null;
                }
            }
        }

        int AddPosition(int[] pulses)
        {
            _positions.Add(pulses);
            return _positions.Count - 1;
        }

        static string Reference(int index) => $"C{index:00000}";

        int[] Pulses(ProgramTarget programTarget)
        {
            double[] joints = programTarget.Target is JointTarget jointTarget
                ? jointTarget.Joints
                : programTarget.Kinematics.Joints;

            return ToPulses(joints);
        }

        int[] ToPulses(double[] joints)
        {
            int count = _system.MechanicalGroups[0].Robot.Joints.Length;
            var pulses = new int[count];

            for (int i = 0; i < count; i++)
            {
                double degrees = _system.RadianToDegree(joints[i], i);
                pulses[i] = _system.DegreeToPulse(degrees, i);
            }

            return pulses;
        }

        // MOVJ: VJ is a percentage of the nominal joint speed. The translation speed value of the target is used directly as that percentage.
        string JointSpeed(ProgramTarget programTarget)
        {
            var speed = programTarget.Target.Speed;
            double percent = speed.TranslationSpeed;

            if (speed.Equals(Speed.Default))
            {
                _program.AddWarning(
                    $"Joint motions use the default speed, written as VJ={percent:0.00}. For MOVJ the speed value is used directly as a percentage of the nominal joint speed.",
                    programTarget.Index,
                    programTarget.Group);
            }

            if (percent > 100)
            {
                _program.AddWarning(
                    $"Joint speed {percent:0.##} is above 100 %, VJ was limited to 100.",
                    programTarget.Index,
                    programTarget.Group);
            }

            percent = Clamp(percent, 0.01, 100.0);
            return $"VJ={percent:0.00}";
        }

        // PL is the positioning precision level, from 0 (stop at the point) to 8 (widest rounding of the corner).
        // The zone distance value is used directly as the PL number, so a zone of distance 0 writes PL=0.
        // Only the default zone (no zone given on the target) writes no PL.
        string PrecisionLevel(ProgramTarget programTarget, bool isLast)
        {
            var zone = programTarget.Target.Zone;

            if (zone.Equals(Zone.Default))
                return "";

            double distance = zone.Distance;
            int level = (int)Round(distance);

            if (Abs(distance - level) > 1e-6 || level is < 0 or > 8)
            {
                _program.AddError(
                    $"Zone distance {distance:0.###} cannot be written as a PL. The zone distance is used as the PL number: use an integer from 0 to 8.",
                    programTarget.Index,
                    programTarget.Group);

                return "";
            }

            if (isLast && level > 0)
            {
                _program.AddWarning(
                    $"PL={level} on the last motion of the program has no effect.",
                    programTarget.Index,
                    programTarget.Group);
            }

            return $" PL={level}";
        }

        // MOVL and MOVC: V is in cm/min, the target speed is in mm/s.
        static string LinearSpeed(Target target) =>
            $"V={target.Speed.TranslationSpeed * MmPerSecondToCmPerMinute:0.0}";

        // Yaskawa tools live in the controller: use the tool number, or the trailing number of its name (for example PINCE_ZIMMER_8).
        int ToolNumber()
        {
            SortedSet<int> numbers = [];

            var tools = _program.Targets
                .SelectMany(t => t.ProgramTargets)
                .Select(t => t.Target.Tool)
                .Distinct();

            foreach (var tool in tools)
            {
                if (tool.Number is int number)
                {
                    _ = numbers.Add(number);
                }
                else if (ReferenceEquals(tool, Tool.Default))
                {
                    _ = numbers.Add(0);
                }
                else if (ToolNumberSuffix().Match(tool.Name) is { Success: true } match
                    && int.TryParse(match.Groups[1].Value, out int suffix))
                {
                    _ = numbers.Add(suffix);
                }
                else
                {
                    _program.AddError($"Tool '{tool.Name}' has no controller tool number. Give it a tool number, or end its name with _<number> (for example PINCE_8).");
                }
            }

            if (numbers.Count > 1)
                _program.AddError($"Yaskawa programs support a single tool, but the targets use tools {string.Join(", ", numbers)}.");

            return numbers.Count > 0 ? numbers.Min : 0;
        }
    }
}

public sealed class YaskawaCommandFormatter : CommandFormatter
{
    public static YaskawaCommandFormatter Instance { get; } = new();

    YaskawaCommandFormatter() { }

    // IO numbers are the controller numbers: OT#(n) for outputs, IN#(n) for inputs.
    protected override string? FormatCommand(Command command, RobotSystem system, Target target) =>
        command switch
        {
            SetDO value => $"DOUT OT#({CommandText.Output(system, value.DO)}) {CommandText.Boolean(value.Value, "ON", "OFF")}",
            Wait value => $"TIMER T={value.Seconds:0.00}",
            PulseDO value => $"PULSE OT#({CommandText.Output(system, value.DO)}) T={value.Length:0.00}",
            WaitDI value => $"WAIT IN#({CommandText.Input(system, value.DI)})={CommandText.Boolean(value.Value, "ON", "OFF")}",
            _ => null
        };
}

static class YaskawaProgramFile
{
    public static void Save(IProgram program, string folder)
    {
        ProgramFile.ValidateFolder(folder);
        var programCode = ProgramFile.RequireCode(program);
        string programDir = ProgramFile.CreateDirectory(folder, program.Name);
        string file = Path.Combine(programDir, $"{program.Name}.JBI");
        ProgramFile.WriteCode(file, programCode[0][0], trailingNewline: true);
    }
}
