using Rhino.Geometry;

namespace Robots;

[Flags]
public enum RobotConfigurations { None = 0, Shoulder = 1, Elbow = 2, Wrist = 4, Undefined = 8 }
public enum Motions { Joint, Linear, Process, Circular }

/// <summary>
/// Position of a target inside the two consecutive targets of a circular motion.
/// The start of the arc is the target before the via target.
/// </summary>
public enum ArcPoints { Via, End }

public class CartesianTarget(Plane plane, RobotConfigurations? configuration = null, Motions motion = Motions.Joint, Tool? tool = null, Speed? speed = null, Zone? zone = null, Command? command = null, Frame? frame = null, double[]? external = null, string[]? externalCustom = null, ArcPoints? arcPoint = null)
    : Target(tool, speed, zone, command, frame, external, externalCustom)
{
    public Plane Plane { get; init => field = ValidatePlane(value); } = ValidatePlane(plane);
    public RobotConfigurations? Configuration { get; init => field = ValidateConfiguration(value); } = ValidateConfiguration(configuration);
    public Motions Motion { get; init => field = ValidateMotion(value); } = ValidateMotion(motion);

    /// <summary>
    /// Role of this target in a circular motion. A circular motion is made of two consecutive targets: via and end.
    /// The start of the arc is always the target before the via target, so the arc goes from the previous target through the via to the end.
    /// Only set when <see cref="Motion"/> is <see cref="Motions.Circular"/>.
    /// </summary>
    public ArcPoints? ArcPoint { get; } = ValidateArcPoint(arcPoint, motion);

    public CartesianTarget(Plane plane, Target target, RobotConfigurations? configuration = null, Motions motion = Motions.Joint, double[]? external = null, ArcPoints? arcPoint = null)
        : this(plane, configuration, motion, target.Tool, target.Speed, target.Zone, target.Command, target.Frame, external ?? target.External, target.ExternalCustom, arcPoint) { }

    protected override Target WithProperties(Tool tool, Speed speed, Zone zone, Command command, Frame frame, double[] external, string[]? externalCustom) =>
        new CartesianTarget(Plane, Configuration, Motion, tool, speed, zone, command, frame, external, externalCustom, ArcPoint);

    public override string ToString()
    {
        string type = $"Cartesian ({Plane.OriginX:0.##},{Plane.OriginY:0.##},{Plane.OriginZ:0.##})";
        string motion = ArcPoint is { } arcPoint ? $", {Motion} {arcPoint}" : $", {Motion}";
        string configuration = Configuration is not null ? $", \"{Configuration}\"" : "";
        string frame = $", Frame ({Frame.Plane.OriginX:0.##},{Frame.Plane.OriginY:0.##},{Frame.Plane.OriginZ:0.##})";
        string tool = $", {Tool}";
        string speed = $", {Speed}";
        string zone = $", {Zone}";
        string commands = Command != Command.Default ? ", Contains commands" : "";
        string external = External.Length > 0 ? $", {External.Length:0} external axes" : "";
        return $"Target ({type}{motion}{configuration}{frame}{tool}{speed}{zone}{commands}{external})";
    }

    static Motions ValidateMotion(Motions motion)
    {
        if (!Enum.IsDefined(motion))
            throw new ArgumentOutOfRangeException(nameof(motion), motion, "Motion is invalid.");

        return motion;
    }

    static ArcPoints? ValidateArcPoint(ArcPoints? arcPoint, Motions motion)
    {
        if (arcPoint is { } value && !Enum.IsDefined(value))
            throw new ArgumentOutOfRangeException(nameof(arcPoint), arcPoint, "Arc point is invalid.");

        if (motion == Motions.Circular && arcPoint is null)
            throw new ArgumentException("Circular motion requires an arc point: via or end.", nameof(arcPoint));

        if (motion != Motions.Circular && arcPoint is not null)
            throw new ArgumentException("An arc point can only be used with circular motion.", nameof(arcPoint));

        return arcPoint;
    }

    static Plane ValidatePlane(Plane plane)
    {
        return plane.IsValid
            ? plane
            : throw new ArgumentException("Target plane is invalid.", nameof(plane));
    }

    static RobotConfigurations? ValidateConfiguration(RobotConfigurations? configuration)
    {
        if (configuration is null)
            return null;

        const RobotConfigurations all = RobotConfigurations.Shoulder | RobotConfigurations.Elbow | RobotConfigurations.Wrist;

        return (configuration.Value & ~all) == 0
            ? configuration
            : throw new ArgumentOutOfRangeException(nameof(configuration), configuration, "Configuration is invalid.");
    }
}
