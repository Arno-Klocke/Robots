using Rhino.Geometry;
using static System.Math;
using static Robots.Util;

namespace Robots;

sealed class YaskawaDefinition : ManufacturerDefinition
{
    public static YaskawaDefinition Instance { get; } = new();
    public override Manufacturers Id => Manufacturers.Yaskawa;

    // Controller numbering: OT#(1), IN#(1)... start at 1.
    public override int? ControllerIOStartIndex => 1;

    public override RobotArm CreateRobot(string model, double payload, MechanismBase mechanismBase, Joint[] joints) =>
        new RobotYaskawa(model, payload, mechanismBase, joints);

    public override RobotSystem CreateSystem(SystemAttributes attributes, List<MechanicalGroup> mechanicalGroups) =>
        new SystemYaskawa(attributes, mechanicalGroups);
}

public class RobotYaskawa : RobotArm
{
    internal RobotYaskawa(string model, double payload, MechanismBase mechanismBase, Joint[] joints)
        : base(model, Manufacturers.Yaskawa, payload, mechanismBase, joints) { }

    private protected override NonSphericalWristKinematics CreateSolver() => new(this);

    // Controller (pendant) degrees = ControllerSign * (solver degrees + ControllerOffset), per joint, defined in the XML.
    // The pulses-per-degree scale is applied afterwards, on the controller degrees (see Joint.PulsesPerDegree).
    public override double DegreeToRadian(double degree, int i)
    {
        var joint = Joints[i];
        return (joint.ControllerSign * degree - joint.ControllerOffset).ToRadians();
    }

    public override double RadianToDegree(double radian, int i)
    {
        var joint = Joints[i];
        return joint.ControllerSign * (radian.ToDegrees() + joint.ControllerOffset);
    }

    protected override double[] DefaultAlpha => [HalfPI, 0, HalfPI, -HalfPI, HalfPI, 0];
    protected override double[] DefaultTheta => [0, 0, 0, 0, 0, 0];
    protected override int[] DefaultSign => [1, 1, 1, 1, 1, 1];
}

public class SystemYaskawa : IndustrialSystem
{
    internal SystemYaskawa(SystemAttributes attributes, List<MechanicalGroup> mechanicalGroups)
        : base(attributes, mechanicalGroups) { }

    public override Manufacturers Manufacturer => Manufacturers.Yaskawa;

    /// <summary>
    /// Converts controller (pendant) degrees to encoder pulses, using the pulsesPerDegree defined in the robot XML.
    /// The joint index spans the whole mechanical group: the robot joints, then the external axes.
    /// </summary>
    public int DegreeToPulse(double degree, int i, int group = 0)
    {
        double pulses = PulsesPerDegree(i, group) * CheckFinite(degree, nameof(degree));
        return checked((int)Round(pulses, MidpointRounding.AwayFromZero));
    }

    /// <summary>
    /// Converts encoder pulses to controller (pendant) degrees, using the pulsesPerDegree defined in the robot XML.
    /// The joint index spans the whole mechanical group: the robot joints, then the external axes.
    /// </summary>
    public double PulseToDegree(double pulse, int i, int group = 0) => CheckFinite(pulse, nameof(pulse)) / PulsesPerDegree(i, group);

    double PulsesPerDegree(int i, int group)
    {
        var joints = MechanicalGroups[group].Joints;

        if (i < 0 || i >= joints.Length)
            throw new ArgumentOutOfRangeException(nameof(i), i, $"Joint index is outside the {joints.Length} joints of mechanical group {group}.");

        return joints[i].PulsesPerDegree
            ?? throw new InvalidOperationException($"Joint {i + 1} of mechanical group {group} has no pulsesPerDegree in the robot XML.");
    }

    protected override IPostProcessor GetDefaultPostprocessor() => new YaskawaPostProcessor();

    public override double[] PlaneToNumbers(Plane plane) => GeometryUtil.PlaneToEulerZYXDegrees(plane);
    public override Plane NumbersToPlane(double[] numbers) => GeometryUtil.EulerZYXDegreesToPlane(numbers);

    public override Plane CartesianLerp(Plane a, Plane b, double t, double min, double max) =>
        GeometryUtil.MatrixLerp(a, b, t, min, max);
}