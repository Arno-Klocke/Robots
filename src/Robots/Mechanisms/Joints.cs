using Rhino.Geometry;

namespace Robots;

public abstract class Joint
{
    public int Index { get; set; }
    public int Number { get; set; }
    internal double A { get; set; }
    internal double D { get; set; }
    internal double Alpha { get; set; }
    internal double Theta { get; set; }
    internal int Sign { get; set; }

    /// <summary>
    /// Controller convention: angle on the controller (degrees) = ControllerSign * (solver angle (degrees) + ControllerOffset).
    /// For Yaskawa this is the angle shown in the Joint frame of the pendant (and of MotoSim).
    /// </summary>
    internal int ControllerSign { get; set; } = 1;
    internal double ControllerOffset { get; set; }

    /// <summary>
    /// Pulse convention (Yaskawa): pulses = PulsesPerDegree * (PulseSign * controller angle (degrees) + PulseOffset).
    /// The defaults (+1, 0) make the pulses proportional to the controller angle.
    /// </summary>
    public int PulseSign { get; internal set; } = 1;
    public double PulseOffset { get; internal set; }

    /// <summary>
    /// Encoder pulses per degree of pulse angle (Yaskawa), that is PulseSign * controller angle + PulseOffset. Null when not defined in the XML.
    /// </summary>
    public double? PulsesPerDegree { get; internal set; }
    public Interval Range { get; internal set; }
    public double MaxSpeed { get; internal set; }
    public Plane Plane { get; set; }
    public Mesh Mesh { get; set; } = default!;
    public Mesh CollisionMesh { get; set; } = default!;
}

public class BaseJoint
{
}

public class RevoluteJoint : Joint
{
}

public class PrismaticJoint : Joint
{
}
