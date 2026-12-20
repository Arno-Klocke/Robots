using Rhino.Geometry;
using static System.Math;

namespace Robots;

public class Positioner : Mechanism
{
    internal Positioner(string model, Manufacturers manufacturer, double payload, MechanismBase mechanismBase, Joint[] joints, bool movesRobot)
        : base(model, manufacturer, payload, mechanismBase, joints, movesRobot) { }

    protected override void SetStartPlanes()
    {
        if (Joints.Length == 1)
        {
            Joints[0].Plane = new(new(Joints[0].A, 0, Joints[0].D), Vector3d.XAxis, Vector3d.YAxis);
        }
        else
        {
            Joints[0].Plane = new(new(0, 0, Joints[0].D), Vector3d.XAxis, Vector3d.ZAxis);
            Joints[1].Plane = new(new(0, Joints[1].A, Joints[0].D + Joints[1].D), Vector3d.XAxis, Vector3d.YAxis);
        }

        // θ turns the plane of the joint around its own axis. The joint plane is the reference frame of the mechanism flange,
        // so θ changes where X points when the joint is at zero, without moving the joint meshes.
        foreach (var joint in Joints.Where(joint => joint.Theta != 0))
        {
            var plane = joint.Plane;
            _ = plane.Rotate(joint.Theta, plane.Normal, plane.Origin);
            joint.Plane = plane;
        }
    }

    private protected override MechanismKinematics CreateSolver() => new PositionerKinematics(this);

    // Controller degrees = ControllerSign * (solver degrees + ControllerOffset). The XML defaults (+1, 0) leave other manufacturers unchanged.
    public override double DegreeToRadian(double degree, int i)
    {
        var joint = Joints[i];
        return (joint.ControllerSign * degree - joint.ControllerOffset) * (PI / 180);
    }

    public override double RadianToDegree(double radian, int i)
    {
        var joint = Joints[i];
        double degree = radian * (180 / PI);

        // Adding a zero offset would turn -0 into +0.
        return joint.ControllerOffset == 0
            ? joint.ControllerSign * degree
            : joint.ControllerSign * (degree + joint.ControllerOffset);
    }
}
