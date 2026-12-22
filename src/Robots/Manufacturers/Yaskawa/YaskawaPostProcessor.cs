using Robots.Commands;
using System.Text.RegularExpressions;
using static System.Math;

namespace Robots;

/// <summary>
/// Generates Yaskawa INFORM (.JBI) jobs with every position stored in pulses.
/// Supports MOVJ, MOVL and MOVC (two targets per arc: via, end; the start is the target before the via) for a single robot and a single tool.
/// A single positioner is supported as external axes: its pulses are written as EC positions on the station group (ST1 by default),
/// joint motions write MOVJ with a +MOVJ on the station, and linear motions write SMOVL. Circular motions write SMOVC with a +MOVJ on the station (no VJ).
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

    // Group that holds the external axes when the XML names none.
    const string DefaultStationGroup = "ST1";

    // VJ written on the +MOVJ of the station group, in percent.
    const string StationJointSpeed = "100.00";

    [GeneratedRegex(@"_(\d+)$")]
    private static partial Regex ToolNumberSuffix();

    [GeneratedRegex(@"^ST[1-9]\d?$")]
    private static partial Regex StationGroupName();

    class PostInstance
    {
        readonly SystemYaskawa _system;
        readonly Program _program;
        readonly List<int[]> _positions = [];
        readonly List<int[]> _externalPositions = [];
        readonly Positioner? _station;
        string _stationGroup = DefaultStationGroup;
        readonly List<string> _instructions = [];

        public List<List<List<string>>> Code { get; }

        public PostInstance(SystemYaskawa system, Program program)
        {
            _system = system;
            _program = program;

            PostProcessorUtil.RejectMultiRobot(program, system, "Yaskawa");
            _station = FindStation();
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

        // The only external mechanism accepted is one positioner that does not move the robot.
        Positioner? FindStation()
        {
            var externals = _system.MechanicalGroups[0].Externals;

            if (externals.Length == 0)
                return null;

            if (externals is not [Positioner { MovesRobot: false } station])
            {
                _program.AddError("Yaskawa programs support a single positioner as external axes. Tracks, custom mechanisms and several external mechanisms are not supported.");
                return null;
            }

            string group = station.ControllerGroup ?? DefaultStationGroup;

            if (!StationGroupName().IsMatch(group))
            {
                _program.AddError($"Controller group '{group}' of the positioner is invalid. Use a station group name such as ST1 or ST2.");
                return null;
            }

            _stationGroup = group;
            return station;
        }

        List<string> Job(int tool)
        {
            int externalCount = _station is null ? 0 : _positions.Count;

            List<string> code =
            [
                "/JOB",
                $"//NAME {_program.Name}",
                "//POS",
                $"///NPOS {_positions.Count},0,{externalCount},0,0,0",
                $"///TOOL {tool}",
                "///POSTYPE PULSE",
                "///PULSE"
            ];

            for (int i = 0; i < _positions.Count; i++)
                code.Add($"{Reference(i)}={string.Join(",", _positions[i])}");

            for (int i = 0; i < _externalPositions.Count; i++)
                code.Add($"{ExternalReference(i)}={string.Join(",", _externalPositions[i])}");

            code.Add("//INST");
            code.Add($"///DATE {DateTime.Now:yyyy/MM/dd HH:mm}");
            code.Add("///ATTR SC,RW");
            code.Add("///GROUP1 RB1");

            if (_station is not null)
                code.Add($"///GROUP2 {_stationGroup}");

            code.Add("NOP");

            PostProcessorUtil.AddInitCommands(code, _program);
            code.AddRange(_instructions);

            // The controller expects a line break after END, like the jobs it exports itself.
            code.Add("END");
            code.Add(string.Empty);
            return code;
        }

        // A circular motion is two consecutive targets (via, end). The arc starts at the target before the via.
        // It is written as circular lines: MOVC, or SMOVC with a positioner (the station position is on the same line, +MOVJ without VJ).
        // The controller moves linearly to the first circular point before it starts the arc, so the start is written again as the first circular line.
        // The controller reads consecutive circular lines as chained arcs: the second arc starts at the end of the first.
        // So an arc that follows another arc with no other line in between does not write its start again: the lines are
        // start, via and end for the first arc, then via and end for each chained arc (3, 5, 7... lines).
        // A line written between two arcs (a command) cuts the chain: the second arc then writes its own start (3 lines).
        // A series of consecutive circular lines must hold an odd number of lines, at least 3, otherwise the job is refused.
        void BuildMotions()
        {
            ProgramTarget? arcVia = null;
            int circularLines = 0;
            int seriesTarget = 0;
            int lastCircularCount = -1;

            for (int j = 0; j < _program.Targets.Count; j++)
            {
                var programTarget = _program.Targets[j].ProgramTargets[0];
                var target = programTarget.Target;

                PostProcessorUtil.AddTargetCommands(_instructions, _program, programTarget, true, WithoutLineComment);

                bool isVia = target is CartesianTarget { Motion: Motions.Circular, ArcPoint: ArcPoints.Via };
                bool isEnd = target is CartesianTarget { Motion: Motions.Circular, ArcPoint: ArcPoints.End };

                // The series goes on only if no line was written since the last circular line.
                bool chained = (isVia || isEnd) && circularLines > 0 && _instructions.Count == lastCircularCount;

                if (!chained)
                    CloseSeries();

                string comment = LineComment(programTarget);
                string ratios = AccelerationRatios(programTarget);

                // Every motion line carries the PL, circular lines included.
                string pl = PrecisionLevel(programTarget, isLast: j == _program.Targets.Count - 1);
                int[] pulses = Pulses(programTarget);
                int[]? stationPulses = _station is null ? null : ExternalPulses(programTarget);

                if (isVia && !chained)
                {
                    if (j == 0)
                        throw new InvalidOperationException("The first target cannot be the via of a circular motion.");

                    // The start of the arc is the target before the via, with the speed of the arc.
                    var start = _program.Targets[j - 1].ProgramTargets[0];
                    int[]? startStation = _station is null ? null : ExternalPulses(start);
                    AddCircularLine(Pulses(start), startStation, target, pl, ratios, "", programTarget.Index);
                }

                if (isVia || isEnd)
                {
                    AddCircularLine(pulses, stationPulses, target, pl, ratios, comment, programTarget.Index);
                }
                else
                {
                    int position = AddPosition(pulses);

                    if (stationPulses is not null)
                        _externalPositions.Add(stationPulses);

                    // The station moves with the robot: it is written on the same line, joint interpolated.
                    string station = _station is null ? "" : $"  +MOVJ {ExternalReference(position)} VJ={StationJointSpeed}";
                    string linear = _station is null ? "MOVL" : "SMOVL";

                    _instructions.Add(programTarget.IsJointMotion
                        ? $"MOVJ {Reference(position)} {JointSpeed(programTarget)}{pl}{ratios}{station}{comment}"
                        : $"{linear} {Reference(position)} {LinearSpeed(target)}{pl}{ratios}{station}{comment}");
                }

                // Commands that run after the via are written after the end of the arc, not between the circular lines.
                if (isVia)
                {
                    arcVia = programTarget;
                    continue;
                }

                // The line count is kept right after each circular line, so the commands written here cut the chain.
                PostProcessorUtil.AddTargetCommands(_instructions, _program, programTarget, false, WithoutLineComment);

                if (isEnd && arcVia is not null)
                {
                    PostProcessorUtil.AddTargetCommands(_instructions, _program, arcVia, false, WithoutLineComment);
                    arcVia = null;
                }
            }

            CloseSeries();

            void AddCircularLine(int[] pulses, int[]? stationPulses, Target speedTarget, string pl, string ratios, string comment, int index)
            {
                int position = AddPosition(pulses);

                if (stationPulses is not null)
                    _externalPositions.Add(stationPulses);

                // On a circular motion the station has no VJ.
                string station = _station is null ? "" : $"  +MOVJ {ExternalReference(position)}";
                string circle = _station is null ? "MOVC" : "SMOVC";

                _instructions.Add($"{circle} {Reference(position)} {LinearSpeed(speedTarget)}{pl}{ratios}{station}{comment}");

                if (circularLines == 0)
                    seriesTarget = index;

                circularLines++;
                lastCircularCount = _instructions.Count;
            }

            void CloseSeries()
            {
                if (circularLines > 0 && (circularLines < 3 || circularLines % 2 == 0))
                {
                    _program.AddError(
                        $"A series of consecutive circular lines needs an odd number of lines, at least 3 (start, via and end, then via and end of each chained arc), but {circularLines} were written.",
                        seriesTarget,
                        0);
                }

                circularLines = 0;
            }
        }

        int AddPosition(int[] pulses)
        {
            _positions.Add(pulses);
            return _positions.Count - 1;
        }

        static string Reference(int index) => $"C{index:00000}";

        static string ExternalReference(int index) => $"E{Reference(index)}";

        static bool IsLineComment(string code) => code.TrimStart().StartsWith("//", StringComparison.Ordinal);

        // Line comments are written at the end of the motion line, not as lines of their own.
        static string WithoutLineComment(string code) => IsLineComment(code) ? "" : code;

        // A custom command whose Yaskawa text starts with // is written at the end of the motion line of its target.
        // Several comments on one target are joined with a space under a single //.
        string LineComment(ProgramTarget programTarget)
        {
            var texts = programTarget.Commands
                .OfType<Robots.Commands.Custom>()
                .Select(custom => custom.TryGetCommand(_system.Manufacturer, out string code) ? code : "")
                .Where(IsLineComment)
                .Select(code => CommandText.OneLine(code.TrimStart()[2..]).Trim())
                .Where(text => text.Length > 0)
                .ToList();

            return texts.Count == 0 ? "" : $" //{string.Join(" ", texts)}";
        }

        int[] Pulses(ProgramTarget programTarget)
        {
            double[] joints = programTarget.Target is JointTarget jointTarget
                ? jointTarget.Joints
                : programTarget.Kinematics.Joints;

            return ToPulses(joints);
        }

        // External axis values of the target are in solver radians. They are written in controller pulses, like the robot joints.
        int[] ExternalPulses(ProgramTarget programTarget)
        {
            var group = _system.MechanicalGroups[0];
            var joints = programTarget.Kinematics.Joints;
            int externalCount = group.ExternalJointCount;

            if (joints.Length != group.RobotJointCount + externalCount)
            {
                throw new InvalidOperationException(
                    $"Target {programTarget.Index} has {joints.Length - group.RobotJointCount} external axis value(s), but {externalCount} are required.");
            }

            // The kinematics hold the external axis values the simulation moves through (continuous from target to target),
            // not the raw values of the target, which can differ by whole turns.
            var pulses = new int[externalCount];

            for (int i = 0; i < externalCount; i++)
            {
                int number = group.RobotJointCount + i;
                double degrees = _system.RadianToDegree(joints[number], number);
                pulses[i] = _system.DegreeToPulse(degrees, number);
            }

            return pulses;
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

        // MOVJ: VJ is a percentage of the nominal joint speed. The axis speed of the target is that percentage.
        // Without an axis speed, the translation speed value of the target is used directly as the percentage.
        string JointSpeed(ProgramTarget programTarget)
        {
            var speed = programTarget.Target.Speed;

            if (speed.AxisSpeed is { } axisSpeed)
                return $"VJ={axisSpeed:0.00}";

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

        // ACC and DEC are the acceleration and deceleration ratios of the controller, in percent.
        // They are written after PL, on every motion line. The controller takes whole numbers.
        string AccelerationRatios(ProgramTarget programTarget)
        {
            var speed = programTarget.Target.Speed;
            return Ratio("ACC", speed.AccelRatio, programTarget) + Ratio("DEC", speed.DecelRatio, programTarget);
        }

        string Ratio(string tag, double? percent, ProgramTarget programTarget)
        {
            if (percent is not { } value)
                return "";

            int level = (int)Round(value);

            if (Abs(value - level) > 1e-6)
            {
                _program.AddError(
                    $"{tag}={value:0.###} cannot be written. The Yaskawa ratio must be a whole number from 20 to 100.",
                    programTarget.Index,
                    programTarget.Group);

                return "";
            }

            return $" {tag}={level}";
        }

        // MOVL and MOVC: the job file stores V in mm/s, like the target speed. The pendant shows it in cm/min (x6).
        static string LinearSpeed(Target target) =>
            $"V={target.Speed.TranslationSpeed:0.0}";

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
