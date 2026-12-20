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

    // Controller (pendant, Joint frame) degrees = ControllerSign * (solver degrees + ControllerOffset), per joint, defined in the XML.
    // The pulses are derived afterwards from the controller degrees (see SystemYaskawa.DegreeToPulse).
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
    /// Converts controller (pendant, Joint frame) degrees to encoder pulses, using the pulsesPerDegree, pulseSign and pulseOffset
    /// defined in the robot XML: pulses = pulsesPerDegree * (pulseSign * degrees + pulseOffset).
    /// The joint index spans the whole mechanical group: the robot joints, then the external axes.
    /// </summary>
    public int DegreeToPulse(double degree, int i, int group = 0)
    {
        var joint = PulseJoint(i, group);
        double pulses = joint.PulsesPerDegree!.Value * (joint.PulseSign * CheckFinite(degree, nameof(degree)) + joint.PulseOffset);
        return checked((int)Round(pulses, MidpointRounding.AwayFromZero));
    }

    /// <summary>
    /// Converts encoder pulses to controller (pendant, Joint frame) degrees, using the pulsesPerDegree, pulseSign and pulseOffset
    /// defined in the robot XML. Inverse of <see cref="DegreeToPulse"/>.
    /// The joint index spans the whole mechanical group: the robot joints, then the external axes.
    /// </summary>
    public double PulseToDegree(double pulse, int i, int group = 0)
    {
        var joint = PulseJoint(i, group);
        double degree = joint.PulseSign * (CheckFinite(pulse, nameof(pulse)) / joint.PulsesPerDegree!.Value - joint.PulseOffset);

        // Avoids returning -0.
        return degree == 0 ? 0 : degree;
    }

    Joint PulseJoint(int i, int group)
    {
        var joints = MechanicalGroups[group].Joints;

        if (i < 0 || i >= joints.Length)
            throw new ArgumentOutOfRangeException(nameof(i), i, $"Joint index is outside the {joints.Length} joints of mechanical group {group}.");

        var joint = joints[i];

        if (joint.PulsesPerDegree is null)
            throw new InvalidOperationException($"Joint {i + 1} of mechanical group {group} has no pulsesPerDegree in the robot XML.");

        return joint;
    }

    protected override IPostProcessor GetDefaultPostprocessor() => new YaskawaPostProcessor();

    public override double[] PlaneToNumbers(Plane plane) => GeometryUtil.PlaneToEulerZYXDegrees(plane);
    public override Plane NumbersToPlane(double[] numbers) => GeometryUtil.EulerZYXDegreesToPlane(numbers);

    public override Plane CartesianLerp(Plane a, Plane b, double t, double min, double max) =>
        GeometryUtil.MatrixLerp(a, b, t, min, max);
}