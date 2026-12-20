using System.Xml.Linq;
using NUnit.Framework;
using Rhino.Geometry;

namespace Robots.Tests;

public class YaskawaAr2010Tests
{
    // AR2010 arm and R2L positioner (external axes J7 and J8) in one mechanical group, with the controller conventions:
    // controller degrees are the Joint frame of the pendant, and the pulses follow from them with pulseSign and pulseOffset.
    const string YaskawaXml = """
        <RobotSystem name="AR2010_R2L" manufacturer="Yaskawa" controller="YRC1000">
          <Mechanisms group="0">
            <RobotArm manufacturer="Yaskawa" model="AR2010" payload="12" solver="SphericalWristKinematics">
              <Base x="0" y="0" z="0" q1="1" q2="0" q3="0" q4="0" />
              <Joints>
                <Revolute number="1" a="150" d="505"
                          minrange="-180" maxrange="180" maxspeed="210"
                          controllerSign="1" controllerOffset="0" pulseSign="1" pulseOffset="0" pulsesPerDegree="1341.380" />
                <Revolute number="2" a="760" d="0" θ="90"
                          minrange="-65" maxrange="195" maxspeed="210"
                          controllerSign="1" controllerOffset="0" pulseSign="-1" pulseOffset="90" pulsesPerDegree="1907.674" />
                <Revolute number="3" a="200" d="0"
                          minrange="-176" maxrange="70" maxspeed="220"
                          controllerSign="1" controllerOffset="-90" pulseSign="1" pulseOffset="90" pulsesPerDegree="1592.889" />
                <Revolute number="4" a="0" d="1082"
                          minrange="-150" maxrange="150" maxspeed="435"
                          controllerSign="1" controllerOffset="0" pulseSign="-1" pulseOffset="0" pulsesPerDegree="1022.862" />
                <Revolute number="5" a="0" d="0"
                          minrange="-135" maxrange="90" maxspeed="435"
                          controllerSign="1" controllerOffset="0" pulseSign="1" pulseOffset="0" pulsesPerDegree="980.239" />
                <Revolute number="6" a="0" d="100" θ="-180"
                          minrange="-210" maxrange="210" maxspeed="700"
                          controllerSign="1" controllerOffset="180" pulseSign="-1" pulseOffset="0" pulsesPerDegree="454.754" />
              </Joints>
            </RobotArm>
            <Positioner manufacturer="Yaskawa" model="R2L" payload="1000">
              <Base x="1201.478" y="3.969" z="49.538" q1="0.705448" q2="-0.001193" q3="0.002218" q4="0.708757" />
              <Joints>
                <Revolute number="7" a="0" d="0"
                          minrange="-120" maxrange="120" maxspeed="135"
                          controllerSign="1" controllerOffset="0" pulseSign="1" pulseOffset="0" pulsesPerDegree="2025.244" />
                <Revolute number="8" a="0" d="-199"
                          minrange="-3600" maxrange="3600" maxspeed="163"
                          controllerSign="-1" controllerOffset="0" pulseSign="1" pulseOffset="0" pulsesPerDegree="1678.222" />
              </Joints>
            </Positioner>
          </Mechanisms>
          <IO useControllerNumbering="true" />
        </RobotSystem>
        """;

    // The workaround used before: KUKA conventions and KUKA solver. The alpha and theta attributes of the real file use
    // ASCII names that the parser ignores, so they are left out here.
    const string KukaXml = """
        <RobotSystem name="AR2010_2" manufacturer="KUKA" controller="KR C4">
          <Mechanisms group="0">
            <RobotArm manufacturer="KUKA" model="AR2010_2" payload="12">
              <Base x="0" y="0" z="0" q1="1" q2="0" q3="0" q4="0" />
              <Joints>
                <Revolute number="1" a="150" d="505" minrange="-180" maxrange="180" maxspeed="210" />
                <Revolute number="2" a="760" d="0" minrange="-195" maxrange="65" maxspeed="210" />
                <Revolute number="3" a="200" d="0" minrange="-70" maxrange="176" maxspeed="220" />
                <Revolute number="4" a="0" d="1082" minrange="-150" maxrange="150" maxspeed="435" />
                <Revolute number="5" a="0" d="0" minrange="-150" maxrange="150" maxspeed="435" />
                <Revolute number="6" a="0" d="100" minrange="-20" maxrange="380" maxspeed="700" />
              </Joints>
            </RobotArm>
            <Positioner manufacturer="KUKA" model="R2L_2" payload="1000">
              <Base x="1201.478" y="3.969" z="49.538" q1="0.705448" q2="-0.001193" q3="0.002218" q4="0.708757" />
              <Joints>
                <Revolute number="7" a="0" d="0" minrange="-120" maxrange="120" maxspeed="135" />
                <Revolute number="8" a="0" d="-199" minrange="-3600" maxrange="3600" maxspeed="163" />
              </Joints>
            </Positioner>
          </Mechanisms>
        </RobotSystem>
        """;

    const string Hc10Xml = """
        <RobotSystem name="HC10" manufacturer="Yaskawa" controller="YRC1000">
          <Mechanisms group="0">
            <RobotArm manufacturer="Yaskawa" model="HC10" payload="10">
              <Base x="0" y="0" z="0" q1="1" q2="0" q3="0" q4="0" />
              <Joints>
                <Revolute number="1" a="0" d="275" minrange="-180" maxrange="180" maxspeed="130" controllerSign="1" controllerOffset="0" pulsesPerDegree="2671.304" />
                <Revolute number="2" a="700" d="0" minrange="-180" maxrange="180" maxspeed="130" controllerSign="-1" controllerOffset="-90" pulsesPerDegree="2671.304" />
                <Revolute number="3" a="0" d="0" minrange="-5" maxrange="355" maxspeed="180" controllerSign="1" controllerOffset="90" pulsesPerDegree="2347.415" />
                <Revolute number="4" a="0" d="500" minrange="-180" maxrange="180" maxspeed="180" controllerSign="-1" controllerOffset="0" pulsesPerDegree="1619.145" />
                <Revolute number="5" a="0" d="-162" minrange="-180" maxrange="180" maxspeed="250" controllerSign="1" controllerOffset="0" pulsesPerDegree="1619.145" />
                <Revolute number="6" a="0" d="130" minrange="-180" maxrange="180" maxspeed="250" controllerSign="-1" controllerOffset="180" pulsesPerDegree="1619.145" />
              </Joints>
            </RobotArm>
          </Mechanisms>
          <IO useControllerNumbering="true" />
        </RobotSystem>
        """;

    // Joints J1 to J8 in solver radians, as given by the kinematics, and the pulses measured on the controller.
    static readonly double[][] Poses =
    [
        [-1.314233, 2.730044, -1.070585, -0.098611, -1.305855, -2.869321, 0, 0],
        [0.366171, 1.639462, -0.381368, -0.17145, -0.904548, -2.693382, -2.09265, 1.271365]
    ];

    static readonly double[][] PosePulses =
    [
        [-101005.919630, -126707.705335, -97707.814621, 5779.164279, -73341.462528, -7094.169963, 0, 0],
        [28142.186416, -7505.257753, -34805.896601, 10047.923578, -50802.622005, -11678.356261, -242826.781924, -122248.119951]
    ];

    // Solver degrees of each joint, from the controller limits.
    static readonly (double Min, double Max)[] SolverLimits =
    [
        (-180, 180), (-65, 195), (-86, 160), (-150, 150), (-135, 90), (-390, 30), (-120, 120), (-3600, 3600)
    ];

    static IndustrialSystem Parse(string xml) =>
        (IndustrialSystem)FileIO.ParseRobotSystem(xml, Plane.WorldXY);

    static SystemYaskawa ParseYaskawa(string xml) => (SystemYaskawa)Parse(xml);

    [Test]
    public void RobotAndPositionerShareOneMechanicalGroup()
    {
        var system = ParseYaskawa(YaskawaXml);
        var group = system.MechanicalGroups.Single();

        Assert.Multiple(() =>
        {
            Assert.That(group.Joints, Has.Length.EqualTo(8));
            Assert.That(group.RobotJointCount, Is.EqualTo(6));
            Assert.That(group.ExternalJointCount, Is.EqualTo(2));
            Assert.That(group.Robot.Solver, Is.TypeOf<SphericalWristKinematics>());
        });
    }

    [TestCase(0)]
    [TestCase(1)]
    public void PosesConvertToControllerPulses(int pose)
    {
        var system = ParseYaskawa(YaskawaXml);
        var joints = system.MechanicalGroups[0].Joints;

        Assert.Multiple(() =>
        {
            for (int i = 0; i < 8; i++)
            {
                double degrees = system.RadianToDegree(Poses[pose][i], i);
                double exact = joints[i].PulsesPerDegree!.Value * (joints[i].PulseSign * degrees + joints[i].PulseOffset);
                int pulses = system.DegreeToPulse(degrees, i);
                double back = system.DegreeToRadian(system.PulseToDegree(pulses, i), i);

                // The reference radians are rounded to six decimals.
                Assert.That(exact, Is.EqualTo(PosePulses[pose][i]).Within(0.5), $"Joint {i + 1} pulses");
                Assert.That(pulses, Is.EqualTo((int)Math.Round(exact, MidpointRounding.AwayFromZero)), $"Joint {i + 1} rounding");
                Assert.That(back, Is.EqualTo(Poses[pose][i]).Within(1e-4), $"Joint {i + 1} round trip");
            }
        });
    }

    [Test]
    public void ExternalAxesAreEnteredInControllerDegrees()
    {
        var system = ParseYaskawa(YaskawaXml);

        double j7 = system.DegreeToRadian(-119.9, 6);
        double j8 = system.DegreeToRadian(-72.844, 7);

        Assert.Multiple(() =>
        {
            // J7 keeps its value and J8 changes sign. The degrees of the reference are rounded to three decimals.
            Assert.That(j7, Is.EqualTo(-2.092650).Within(1e-5));
            Assert.That(j8, Is.EqualTo(1.271365).Within(1e-5));
            Assert.That(system.DegreeToPulse(-119.9, 6), Is.EqualTo(-242827));
            Assert.That(system.DegreeToPulse(-72.844, 7), Is.EqualTo(-122248));
            Assert.That(system.RadianToDegree(j7, 6), Is.EqualTo(-119.9).Within(1e-9));
            Assert.That(system.RadianToDegree(j8, 7), Is.EqualTo(-72.844).Within(1e-9));
        });
    }

    // Pose typed in the Joint frame of MotoSim and the pulses it shows. MotoSim truncates the typed value where the plugin rounds,
    // hence the tolerance of one pulse.
    static readonly double[] MotoSimJoints = [30, 60, -40, 50, 40, 70, 40, 100];
    static readonly int[] MotoSimPulses = [40241, 57230, 79644, -51143, 39209, -31832, 81009, 167822];

    [Test]
    public void JointDegreesOfTheControllerGiveTheControllerPulses()
    {
        var system = ParseYaskawa(YaskawaXml);

        Assert.Multiple(() =>
        {
            for (int i = 0; i < 8; i++)
            {
                Assert.That(system.DegreeToPulse(MotoSimJoints[i], i), Is.EqualTo(MotoSimPulses[i]).Within(1), $"Joint {i + 1} pulses");
                Assert.That(system.PulseToDegree(MotoSimPulses[i], i), Is.EqualTo(MotoSimJoints[i]).Within(5e-3), $"Joint {i + 1} degrees");
            }
        });
    }

    [Test]
    public void RadiansToDegreesGivesTheJointFrameOfTheController()
    {
        var system = ParseYaskawa(YaskawaXml);

        Assert.Multiple(() =>
        {
            for (int i = 0; i < 8; i++)
            {
                double radians = system.DegreeToRadian(MotoSimJoints[i], i);
                Assert.That(system.RadianToDegree(radians, i), Is.EqualTo(MotoSimJoints[i]).Within(1e-9), $"Joint {i + 1} round trip");
            }
        });
    }

    [Test]
    public void PulseZeroIsTheJointPoseOfTheController()
    {
        var system = ParseYaskawa(YaskawaXml);
        double[] jointsAtPulseZero = [0, 90, -90, 0, 0, 0, 0, 0];

        Assert.Multiple(() =>
        {
            for (int i = 0; i < 8; i++)
            {
                Assert.That(system.DegreeToPulse(jointsAtPulseZero[i], i), Is.Zero, $"Joint {i + 1} pulses");
                Assert.That(system.PulseToDegree(0, i), Is.EqualTo(jointsAtPulseZero[i]).Within(1e-12), $"Joint {i + 1} degrees");
            }
        });
    }

    [Test]
    public void JointWithoutPulseAttributesKeepsPlainPulses()
    {
        var system = ParseYaskawa(Hc10Xml);
        var joint = system.MechanicalGroups[0].Joints[1];

        Assert.Multiple(() =>
        {
            Assert.That(joint.PulseSign, Is.EqualTo(1));
            Assert.That(joint.PulseOffset, Is.Zero);
            Assert.That(system.DegreeToPulse(10, 1), Is.EqualTo(26713));
            Assert.That(system.PulseToDegree(26713.04, 1), Is.EqualTo(10).Within(1e-9));
        });
    }

    [Test]
    public void InvalidPulseSignIsRejected()
    {
        string xml = YaskawaXml.Replace("pulseSign=\"-1\" pulseOffset=\"90\" pulsesPerDegree=\"1907.674\"", "pulseSign=\"2\" pulseOffset=\"90\" pulsesPerDegree=\"1907.674\"", StringComparison.Ordinal);

        var error = Assert.Throws<ArgumentException>(() => Parse(xml));

        Assert.That(error!.Message, Does.Contain("pulseSign"));
    }

    [Test]
    public void JointLimitsAreControllerLimits()
    {
        var system = ParseYaskawa(YaskawaXml);
        var joints = system.MechanicalGroups[0].Joints;

        Assert.Multiple(() =>
        {
            for (int i = 0; i < joints.Length; i++)
            {
                Assert.That(joints[i].Range.T0 * 180 / Math.PI, Is.EqualTo(SolverLimits[i].Min).Within(1e-9), $"Joint {i + 1} minimum");
                Assert.That(joints[i].Range.T1 * 180 / Math.PI, Is.EqualTo(SolverLimits[i].Max).Within(1e-9), $"Joint {i + 1} maximum");
            }
        });
    }

    // Joint 2 limit on the controller: -65 to 195 in Joint degrees, that is -105 to 155 in pulse degrees (pulse angle = 90 - Joint angle).
    // The other joints stay at pulse zero.
    [TestCase(-60, false)]
    [TestCase(-70, true)]
    public void RobotJointTwoUsesTheControllerLimit(double jointDegrees, bool outOfRange)
    {
        var system = ParseYaskawa(YaskawaXml);
        var joints = Enumerable.Range(0, 6)
            .Select(i => system.DegreeToRadian(i == 1 ? jointDegrees : system.PulseToDegree(0, i), i))
            .ToArray();

        var solution = system.Kinematics([new JointTarget(joints, external: [0, 0])])[0];

        Assert.That(solution.Errors.Any(error => error.Contains("permitted range")), Is.EqualTo(outOfRange));
    }

    [Test]
    public void YaskawaXmlSolvesLikeTheKukaWorkaround()
    {
        var kuka = Parse(KukaXml);
        var yaskawa = Parse(YaskawaXml);

        foreach (var pose in Poses)
        {
            double[] external = pose[6..];
            JointTarget jointTarget = new(pose[..6], external: external);
            var expectedPose = kuka.Kinematics([jointTarget])[0];
            var actualPose = yaskawa.Kinematics([jointTarget])[0];

            AssertSameSolution(expectedPose, actualPose);

            CartesianTarget cartesianTarget = new(expectedPose.Planes[^1], external: external);
            var expectedCartesian = kuka.Kinematics([cartesianTarget], [pose])[0];
            var actualCartesian = yaskawa.Kinematics([cartesianTarget], [pose])[0];

            AssertSameSolution(expectedCartesian, actualCartesian);
            Assert.That(actualCartesian.Joints, Is.EqualTo(pose).Within(1e-6));
        }
    }

    static void AssertSameSolution(KinematicSolution expected, KinematicSolution actual)
    {
        Assert.Multiple(() =>
        {
            Assert.That(expected.Errors, Is.Empty);
            Assert.That(actual.Errors, Is.Empty);
            Assert.That(actual.Joints, Is.EqualTo(expected.Joints).Within(1e-9));
            Assert.That(actual.Planes, Has.Length.EqualTo(expected.Planes.Length));

            for (int i = 0; i < expected.Planes.Length; i++)
            {
                Assert.That(actual.Planes[i].Origin.DistanceTo(expected.Planes[i].Origin), Is.LessThan(1e-9), $"Plane {i} origin");
                Assert.That(GeometryMath.RotationAngle(actual.Planes[i], expected.Planes[i]), Is.LessThan(1e-9), $"Plane {i} rotation");
            }
        });
    }

    [Test]
    public void ArmWithoutSolverAttributeKeepsTheNonSphericalSolver()
    {
        var system = Parse(Hc10Xml);

        Assert.That(system.MechanicalGroups[0].Robot.Solver, Is.TypeOf<NonSphericalWristKinematics>());
    }

    [Test]
    public void UnknownSolverListsTheValidNames()
    {
        string xml = YaskawaXml.Replace("solver=\"SphericalWristKinematics\"", "solver=\"SphericalWrist\"", StringComparison.Ordinal);

        var error = Assert.Throws<ArgumentException>(() => Parse(xml));

        Assert.That(error!.Message, Does.Contain("'SphericalWrist' was not found")
            .And.Contain("SphericalWristKinematics")
            .And.Contain("NonSphericalWristKinematics"));
    }

    [Test]
    public void SphericalSolverRejectsAnOffsetWrist()
    {
        string xml = YaskawaXml.Replace("<Revolute number=\"5\" a=\"0\" d=\"0\"", "<Revolute number=\"5\" a=\"0\" d=\"-162\"", StringComparison.Ordinal);

        var error = Assert.Throws<ArgumentException>(() => Parse(xml));

        Assert.That(error!.Message, Does.Contain("'SphericalWristKinematics' does not support robot geometry"));
    }

    [Test]
    public void NonSphericalSolverRejectsASphericalWrist()
    {
        string xml = YaskawaXml.Replace("solver=\"SphericalWristKinematics\"", "solver=\"NonSphericalWristKinematics\"", StringComparison.Ordinal);

        var error = Assert.Throws<ArgumentException>(() => Parse(xml));

        Assert.That(error!.Message, Does.Contain("'NonSphericalWristKinematics' does not support robot geometry"));
    }

    [Test]
    public void PositionerKeepsPlainDegreesWithoutControllerAttributes()
    {
        var xml = XElement.Parse(TestRobots.AbbIrb120Xml);
        xml.Element("Mechanisms")!.Add(XElement.Parse("""
            <Positioner model="External" manufacturer="ABB" payload="0">
              <Base x="0" y="0" z="0" q1="1" q2="0" q3="0" q4="0"/>
              <Joints><Revolute number="7" a="0" d="0" minrange="-360" maxrange="360" maxspeed="90"/></Joints>
            </Positioner>
            """));

        var system = Parse(xml.ToString());

        Assert.Multiple(() =>
        {
            Assert.That(system.DegreeToRadian(90, 6), Is.EqualTo(90 * (Math.PI / 180)));
            Assert.That(system.RadianToDegree(Math.PI / 2, 6), Is.EqualTo(Math.PI / 2 * (180 / Math.PI)));
            Assert.That(BitConverter.DoubleToInt64Bits(system.RadianToDegree(-0.0, 6)), Is.EqualTo(long.MinValue));
        });
    }

    static string[] JobLines(Program program) => TestRobots.FlattenCode(program).Split('\n');

    // Poses 0 and 1 as joint targets. The expected integers are the pulses of the spec (T1) rounded to the nearest.
    [Test]
    public void JointTargetsWriteStationPositionsOnTheSameLine()
    {
        var system = Parse(YaskawaXml);
        JointTarget start = new(Poses[0][..6], external: Poses[0][6..]);
        JointTarget end = new(Poses[1][..6], external: Poses[1][6..]);

        Program program = new("P", system, [TestRobots.Toolpath(start, end)]);
        var lines = JobLines(program);

        Assert.Multiple(() =>
        {
            Assert.That(program.Errors, Is.Empty);
            Assert.That(lines, Does.Contain("///NPOS 2,0,2,0,0,0"));
            Assert.That(lines, Does.Contain("C00000=-101006,-126708,-97708,5779,-73341,-7094"));
            Assert.That(lines, Does.Contain("C00001=28142,-7505,-34806,10048,-50803,-11678"));
            Assert.That(lines, Does.Contain("EC00000=0,0"));
            Assert.That(lines, Does.Contain("EC00001=-242827,-122248"));
            Assert.That(lines, Does.Contain("///GROUP1 RB1"));
            Assert.That(lines, Does.Contain("///GROUP2 ST1"));
            Assert.That(lines.Single(line => line.StartsWith("MOVJ C00000", StringComparison.Ordinal)), Does.EndWith("  +MOVJ EC00000 VJ=100.00"));
            Assert.That(lines.Single(line => line.StartsWith("MOVJ C00001", StringComparison.Ordinal)), Does.EndWith("  +MOVJ EC00001 VJ=100.00"));
        });
    }

    [Test]
    public void StationGroupIsOrderedBeforeTheInstructionsAndAfterTheRobotGroup()
    {
        var system = Parse(YaskawaXml);
        Program program = new("P", system, [TestRobots.Toolpath(new JointTarget(Poses[0][..6], external: [0, 0]))]);
        var lines = JobLines(program).ToList();

        Assert.Multiple(() =>
        {
            Assert.That(lines.IndexOf("///GROUP2 ST1"), Is.EqualTo(lines.IndexOf("///GROUP1 RB1") + 1));
            Assert.That(lines.IndexOf("NOP"), Is.EqualTo(lines.IndexOf("///GROUP2 ST1") + 1));
            Assert.That(lines.IndexOf("//INST"), Is.GreaterThan(lines.IndexOf("EC00000=0,0")));
        });
    }

    [Test]
    public void LinearMotionWithAPositionerWritesSmovl()
    {
        var system = Parse(YaskawaXml);
        double[] external = Poses[1][6..];
        JointTarget start = new(Poses[1][..6], external: external);
        var plane = system.Kinematics([start])[0].Planes[^1];
        plane.Origin += new Vector3d(0, 0, 5);
        CartesianTarget linear = new(plane, motion: Motions.Linear, speed: new Speed(50), external: external);

        Program program = new("P", system, [TestRobots.Toolpath(start, linear)]);
        var lines = JobLines(program);

        Assert.Multiple(() =>
        {
            Assert.That(program.Errors, Is.Empty);
            Assert.That(lines, Has.Some.StartsWith("SMOVL C00001 V=50.0").And.EndsWith("  +MOVJ EC00001 VJ=100.00"));
            Assert.That(lines, Has.None.StartsWith("MOVL "));
            Assert.That(lines, Does.Contain("EC00001=-242827,-122248"));
        });
    }

    // Arc on a circle around the home point: the via and the end targets. The arc starts at the target before the via.
    // Each point has its own station position. The command, if any, is on the end target.
    static CartesianTarget[] Arc(RobotSystem system, JointTarget home, double startAngle, double[][] externals, Command? endCommand = null)
    {
        var startPlane = system.Kinematics([home])[0].Planes[^1];
        const double radius = 20;
        Point3d center = new(startPlane.Origin.X + radius, startPlane.Origin.Y, startPlane.Origin.Z);

        Plane PlaneAt(double angle)
        {
            Point3d point = new(center.X + radius * Math.Cos(Math.PI + angle), center.Y + radius * Math.Sin(Math.PI + angle), center.Z);
            return new(point, startPlane.XAxis, startPlane.YAxis);
        }

        double step = Math.PI / 4;

        return
        [
            new CartesianTarget(PlaneAt(startAngle + step), motion: Motions.Circular, speed: new Speed(50), external: externals[0], arcPoint: ArcPoints.Via),
            new CartesianTarget(PlaneAt(startAngle + 2 * step), motion: Motions.Circular, speed: new Speed(50), command: endCommand, external: externals[1], arcPoint: ArcPoints.End)
        ];
    }

    // The same system without its positioner: circular lines are written as MOVC.
    static IndustrialSystem ParseWithoutPositioner() =>
        Parse(System.Text.RegularExpressions.Regex.Replace(YaskawaXml, "<Positioner.*?</Positioner>", "", System.Text.RegularExpressions.RegexOptions.Singleline));

    static string[] LinesStartingWith(Program program, string prefix) =>
        [.. JobLines(program).Where(line => line.StartsWith(prefix, StringComparison.Ordinal))];

    [Test]
    public void PositionerThetaTurnsTheFlangePlaneAroundTheJointAxis()
    {
        static Plane Flange(string xml)
        {
            var system = Parse(xml);
            return system.MechanicalGroups[0].Externals[0].Joints[1].Plane;
        }

        var plain = Flange(YaskawaXml);
        var turned = Flange(YaskawaXml.Replace("d=\"-199\"", "d=\"-199\" θ=\"90\"", StringComparison.Ordinal));

        Assert.Multiple(() =>
        {
            Assert.That(Vector3d.VectorAngle(plain.XAxis, turned.XAxis), Is.EqualTo(Math.PI / 2).Within(1e-9));
            Assert.That(Vector3d.VectorAngle(plain.Normal, turned.Normal), Is.LessThan(1e-9));
            Assert.That(turned.Origin.DistanceTo(plain.Origin), Is.LessThan(1e-9));
        });
    }

    [Test]
    public void CircularMotionWithAPositionerWritesTheStartViaAndEndAsSmovc()
    {
        var system = Parse(YaskawaXml);
        JointTarget home = new(Poses[0][..6], external: [0, 0]);
        var arc = Arc(system, home, 0, [[0.1, 0.2], [0.2, 0.4]]);

        Program program = new("P", system, [TestRobots.Toolpath(home, arc[0], arc[1])]);

        Assert.That(program.Errors, Is.Empty);

        var circular = LinesStartingWith(program, "SMOVC ");
        var lines = JobLines(program);

        string Position(string reference) =>
            lines.Single(line => line.StartsWith(reference + "=", StringComparison.Ordinal))[(reference.Length + 1)..];

        Assert.Multiple(() =>
        {
            Assert.That(circular, Has.Length.EqualTo(3));
            Assert.That(circular, Has.All.Contain("  +MOVJ EC"));
            Assert.That(circular, Has.None.Contain("VJ="));
            Assert.That(lines, Has.None.StartsWith("MOVC "));

            // The first circular line is the target before the via, here the home target.
            Assert.That(Position("C00001"), Is.EqualTo(Position("C00000")));
            Assert.That(Position("EC00001"), Is.EqualTo(Position("EC00000")));
        });
    }

    [Test]
    public void ChainedArcsWriteTheStartOnlyOnce()
    {
        var system = Parse(YaskawaXml);
        JointTarget home = new(Poses[0][..6], external: [0, 0]);
        var first = Arc(system, home, 0, [[0.1, 0.2], [0.2, 0.4]]);
        var second = Arc(system, home, 2 * Math.PI / 4, [[0.3, 0.6], [0.4, 0.8]]);

        Program program = new("P", system, [TestRobots.Toolpath(home, first[0], first[1], second[0], second[1])]);

        Assert.That(program.Errors, Is.Empty);
        Assert.That(LinesStartingWith(program, "SMOVC "), Has.Length.EqualTo(5));
    }

    [Test]
    public void ACommandBetweenTwoArcsCutsTheChainAndTheSecondArcWritesItsStart()
    {
        var system = Parse(YaskawaXml);
        JointTarget home = new(Poses[0][..6], external: [0, 0]);
        var first = Arc(system, home, 0, [[0.1, 0.2], [0.2, 0.4]], new Robots.Commands.Wait(1));
        var second = Arc(system, home, 2 * Math.PI / 4, [[0.3, 0.6], [0.4, 0.8]]);

        Program program = new("P", system, [TestRobots.Toolpath(home, first[0], first[1], second[0], second[1])]);
        var lines = JobLines(program);

        Assert.Multiple(() =>
        {
            Assert.That(program.Errors, Is.Empty);
            Assert.That(LinesStartingWith(program, "SMOVC "), Has.Length.EqualTo(6));
            Assert.That(lines, Does.Contain("TIMER T=1.00"));
        });
    }

    [Test]
    public void CircularMotionWithoutAPositionerWritesMovcLines()
    {
        var system = ParseWithoutPositioner();
        JointTarget home = new(Poses[0][..6]);
        var arc = Arc(system, home, 0, [[], []]);
        var second = Arc(system, home, 2 * Math.PI / 4, [[], []]);

        Program single = new("Single", system, [TestRobots.Toolpath(home, arc[0], arc[1])]);
        Program chained = new("Chained", system, [TestRobots.Toolpath(home, arc[0], arc[1], second[0], second[1])]);

        Assert.Multiple(() =>
        {
            Assert.That(single.Errors, Is.Empty);
            Assert.That(chained.Errors, Is.Empty);
            Assert.That(LinesStartingWith(single, "MOVC "), Has.Length.EqualTo(3));
            Assert.That(LinesStartingWith(chained, "MOVC "), Has.Length.EqualTo(5));
            Assert.That(JobLines(single), Has.None.StartsWith("SMOVC "));
        });
    }

    [Test]
    public void ASeriesOfCircularLinesWithAnEvenCountIsRefused()
    {
        var system = ParseWithoutPositioner();
        JointTarget home = new(Poses[0][..6]);
        var arc = Arc(system, home, 0, [[], []]);

        // A command before the end target cuts the series after the start and the via: two lines.
        CartesianTarget cutEnd = new(arc[1].Plane, motion: Motions.Circular, speed: new Speed(50), command: new Robots.Commands.Wait(1, runBefore: true), arcPoint: ArcPoints.End);

        Program program = new("P", system, [TestRobots.Toolpath(home, arc[0], cutEnd)]);

        Assert.That(program.Errors.Any(error => error.Contains("odd number of lines, at least 3")), Is.True);
    }

    [Test]
    public void ControllerGroupNamesTheStation()
    {
        string xml = YaskawaXml.Replace("<Positioner manufacturer=\"Yaskawa\"", "<Positioner controllerGroup=\"ST2\" manufacturer=\"Yaskawa\"", StringComparison.Ordinal);
        var system = Parse(xml);
        Program program = new("P", system, [TestRobots.Toolpath(new JointTarget(Poses[0][..6], external: [0, 0]))]);

        Assert.Multiple(() =>
        {
            Assert.That(system.MechanicalGroups[0].Externals[0].ControllerGroup, Is.EqualTo("ST2"));
            Assert.That(program.Errors, Is.Empty);
            Assert.That(JobLines(program), Does.Contain("///GROUP2 ST2"));
        });
    }

    [Test]
    public void InvalidControllerGroupIsAProgramError()
    {
        string xml = YaskawaXml.Replace("<Positioner manufacturer=\"Yaskawa\"", "<Positioner controllerGroup=\"Table\" manufacturer=\"Yaskawa\"", StringComparison.Ordinal);
        var system = Parse(xml);
        Program program = new("P", system, [TestRobots.Toolpath(new JointTarget(Poses[0][..6], external: [0, 0]))]);

        Assert.That(program.Errors, Has.Some.Contains("Controller group 'Table'"));
    }

    [Test]
    public void ControllerGroupIsRejectedOnARobotArm()
    {
        string xml = YaskawaXml.Replace("<RobotArm manufacturer=\"Yaskawa\"", "<RobotArm controllerGroup=\"RB1\" manufacturer=\"Yaskawa\"", StringComparison.Ordinal);

        var error = Assert.Throws<ArgumentException>(() => Parse(xml));

        Assert.That(error!.Message, Does.Contain("controllerGroup"));
    }

    [Test]
    public void LineCommentsAreWrittenAtTheEndOfTheMotionLine()
    {
        var system = Parse(YaskawaXml);
        Robots.Commands.Custom approach = new(command: "//Approche", manufacturer: Manufacturers.Yaskawa);
        Robots.Commands.Custom first = new(command: "//Retrait", manufacturer: Manufacturers.Yaskawa);
        Robots.Commands.Custom second = new(command: "// fin", manufacturer: Manufacturers.Yaskawa);
        Robots.Commands.Group both = new([first, second]);
        Robots.Commands.Group withWait = new([approach, new Robots.Commands.Wait(1)]);

        JointTarget start = new(Poses[0][..6], command: withWait, external: Poses[0][6..]);
        JointTarget end = new(Poses[1][..6], command: both, external: Poses[1][6..]);

        Program program = new("P", system, [TestRobots.Toolpath(start, end)]);
        var lines = JobLines(program);

        Assert.Multiple(() =>
        {
            Assert.That(program.Errors, Is.Empty);
            Assert.That(lines.Single(line => line.StartsWith("MOVJ C00000", StringComparison.Ordinal)), Does.EndWith("  +MOVJ EC00000 VJ=100.00 //Approche"));
            Assert.That(lines.Single(line => line.StartsWith("MOVJ C00001", StringComparison.Ordinal)), Does.EndWith("  +MOVJ EC00001 VJ=100.00 //Retrait fin"));
            Assert.That(lines, Has.None.StartsWith("//Approche"));
            Assert.That(lines, Has.None.StartsWith("//Retrait"));
            Assert.That(lines, Does.Contain("TIMER T=1.00"));
        });
    }

    [Test]
    public void LineCommentsAlsoApplyWithoutAPositioner()
    {
        var robot = TestRobots.YaskawaIrb120Geometry();
        Robots.Commands.Custom comment = new(command: "//Home", manufacturer: Manufacturers.Yaskawa);
        JointTarget home = new([0, 0.5, 0.3, 0, 0.8, 0], command: comment);

        Program program = new("P", robot, [TestRobots.Toolpath(home)]);
        var lines = JobLines(program);

        Assert.Multiple(() =>
        {
            Assert.That(program.Errors, Is.Empty);
            Assert.That(lines.Single(line => line.StartsWith("MOVJ C00000", StringComparison.Ordinal)), Does.EndWith(" //Home"));
            Assert.That(lines, Has.None.EqualTo("//Home"));
        });
    }

    [Test]
    public void AxisSpeedIsWrittenAsVjOnJointMotions()
    {
        var system = Parse(YaskawaXml);
        JointTarget target = new(Poses[0][..6], speed: new Speed(axisSpeed: 35), external: [0, 0]);

        Program program = new("P", system, [TestRobots.Toolpath(target)]);
        var lines = JobLines(program);

        Assert.Multiple(() =>
        {
            Assert.That(program.Errors, Is.Empty);
            Assert.That(program.Warnings, Has.None.Contains("Joint"));
            Assert.That(lines, Does.Contain("MOVJ C00000 VJ=35.00  +MOVJ EC00000 VJ=100.00"));
        });
    }

    [Test]
    public void WithoutAxisSpeedTheTranslationSpeedStaysTheVjValue()
    {
        var system = Parse(YaskawaXml);
        JointTarget limited = new(Poses[0][..6], speed: new Speed(600), external: [0, 0]);
        JointTarget direct = new(Poses[0][..6], speed: new Speed(20), external: [0, 0]);

        Program fast = new("P", system, [TestRobots.Toolpath(limited)]);
        Program slow = new("P", system, [TestRobots.Toolpath(direct)]);

        Assert.Multiple(() =>
        {
            Assert.That(JobLines(fast), Does.Contain("MOVJ C00000 VJ=100.00  +MOVJ EC00000 VJ=100.00"));
            Assert.That(fast.Warnings, Has.Some.Contains("above 100"));
            Assert.That(JobLines(slow), Does.Contain("MOVJ C00000 VJ=20.00  +MOVJ EC00000 VJ=100.00"));
        });
    }

    [Test]
    public void AxisSpeedDoesNotSlowTheExternalAxes()
    {
        var system = Parse(YaskawaXml);

        double Duration(double? axisSpeed)
        {
            Speed speed = new(1e5, 100, axisSpeed: axisSpeed);
            JointTarget start = new(Poses[1][..6], speed: speed, external: [0, 0]);
            JointTarget end = new(Poses[1][..6], speed: speed, external: Poses[1][6..]);
            Program program = new("P", system, [TestRobots.Toolpath(start, end)]);

            return program.Duration;
        }

        Assert.Multiple(() =>
        {
            Assert.That(Duration(null), Is.GreaterThan(0));
            Assert.That(Duration(10), Is.EqualTo(Duration(null)));
        });
    }

    [Test]
    public void AccelAndDecelRatiosAreWrittenOnJointMotions()
    {
        var system = Parse(YaskawaXml);
        JointTarget target = new(Poses[0][..6], speed: new Speed(20, accelRatio: 20, decelRatio: 40), external: [0, 0]);

        Program program = new("P", system, [TestRobots.Toolpath(target)]);
        var lines = JobLines(program);

        Assert.Multiple(() =>
        {
            Assert.That(program.Errors, Is.Empty);
            Assert.That(lines, Does.Contain("MOVJ C00000 VJ=20.00 ACC=20 DEC=40  +MOVJ EC00000 VJ=100.00"));
        });
    }

    [Test]
    public void AccelAndDecelRatiosAreWrittenOnLinearMotions()
    {
        var system = Parse(YaskawaXml);
        double[] external = Poses[1][6..];
        JointTarget start = new(Poses[1][..6], external: external);
        var plane = system.Kinematics([start])[0].Planes[^1];
        plane.Origin += new Vector3d(0, 0, 5);
        CartesianTarget linear = new(plane, motion: Motions.Linear, speed: new Speed(50, accelRatio: 20, decelRatio: 30), external: external);

        Program program = new("P", system, [TestRobots.Toolpath(start, linear)]);
        var lines = JobLines(program);

        Assert.Multiple(() =>
        {
            Assert.That(program.Errors, Is.Empty);
            Assert.That(lines, Does.Contain("SMOVL C00001 V=50.0 ACC=20 DEC=30  +MOVJ EC00001 VJ=100.00"));
        });
    }

    [Test]
    public void OnlyTheGivenRatioIsWritten()
    {
        var system = Parse(YaskawaXml);
        JointTarget target = new(Poses[0][..6], speed: new Speed(20, accelRatio: 25), external: [0, 0]);

        Program program = new("P", system, [TestRobots.Toolpath(target)]);
        var lines = JobLines(program);

        Assert.Multiple(() =>
        {
            Assert.That(lines, Does.Contain("MOVJ C00000 VJ=20.00 ACC=25  +MOVJ EC00000 VJ=100.00"));
            Assert.That(lines, Has.None.Contains("DEC="));
        });
    }

    [Test]
    public void WithoutRatiosNoAccNorDecIsWritten()
    {
        var system = Parse(YaskawaXml);
        JointTarget target = new(Poses[0][..6], speed: new Speed(20), external: [0, 0]);

        var lines = JobLines(new Program("P", system, [TestRobots.Toolpath(target)]));

        Assert.Multiple(() =>
        {
            Assert.That(lines, Has.None.Contains("ACC="));
            Assert.That(lines, Has.None.Contains("DEC="));
        });
    }

    [Test]
    public void ARatioThatIsNotAWholeNumberIsAProgramError()
    {
        var system = Parse(YaskawaXml);
        JointTarget target = new(Poses[0][..6], speed: new Speed(20, accelRatio: 20.5), external: [0, 0]);

        Program program = new("P", system, [TestRobots.Toolpath(target)]);

        Assert.That(program.Errors, Has.Some.Contains("ACC=20.5"));
    }
}
