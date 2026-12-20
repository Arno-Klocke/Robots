using NUnit.Framework;
using Rhino.Geometry;

namespace Robots.Tests;

public class CircularMotionTests
{
    const double Radius = 100;

    static Plane At(double x, double y, double z) => new(new Point3d(x, y, z), Vector3d.XAxis, Vector3d.YAxis);

    static Plane Lerp(Plane a, Plane b, double t) => GeometryUtil.QuaternionLerp(a, b, t, 0.0, 1.0);

    static CircularArc Arc(Plane start, Plane via, Plane end) => CircularArc.Create(start, via, end, Lerp);

    [Test]
    public void ArcFollowsTheCircleThroughTheThreePoints()
    {
        var start = At(Radius, 0, 0);
        var via = At(0, Radius, 0);
        var end = At(-Radius, 0, 0);
        var arc = Arc(start, via, end);
        double quarter = Math.PI / 4;

        Assert.Multiple(() =>
        {
            Assert.That(arc.Radius, Is.EqualTo(Radius).Within(1e-9));
            Assert.That(arc.Angle, Is.EqualTo(Math.PI).Within(1e-9));
            Assert.That(arc.Length, Is.EqualTo(Radius * Math.PI).Within(1e-9));
            Assert.That(arc.At(0).Origin.DistanceTo(start.Origin), Is.LessThan(1e-9));
            Assert.That(arc.At(0.5).Origin.DistanceTo(via.Origin), Is.LessThan(1e-9));
            Assert.That(arc.At(1).Origin.DistanceTo(end.Origin), Is.LessThan(1e-9));
            Assert.That(arc.At(0.25).Origin.DistanceTo(new Point3d(Radius * Math.Cos(quarter), Radius * Math.Sin(quarter), 0)), Is.LessThan(1e-9));
        });
    }

    [TestCase(1.0)]
    [TestCase(-1.0)]
    public void ArcPassesThroughTheViaOnTheSideOfTheViaPoint(double side)
    {
        var start = At(Radius, 0, 0);
        var via = At(0, side * Radius, 0);
        var end = At(-Radius, 0, 0);
        var arc = Arc(start, via, end);

        Assert.That(arc.At(0.5).Origin.DistanceTo(via.Origin), Is.LessThan(1e-9));
    }

    [Test]
    public void ArcCanSweepMoreThanHalfACircle()
    {
        var arc = Arc(At(Radius, 0, 0), At(-Radius, 0, 0), At(0, -Radius, 0));

        Assert.Multiple(() =>
        {
            Assert.That(arc.Angle, Is.EqualTo(1.5 * Math.PI).Within(1e-9));
            Assert.That(arc.At(2.0 / 3.0).Origin.DistanceTo(new Point3d(-Radius, 0, 0)), Is.LessThan(1e-9));
        });
    }

    [Test]
    public void ArcOrientationInterpolatesThroughTheViaOrientation()
    {
        var start = At(Radius, 0, 0);
        var via = At(0, Radius, 0);
        var end = At(-Radius, 0, 0);
        _ = via.Rotate(Math.PI / 6, Vector3d.ZAxis, via.Origin);
        _ = end.Rotate(Math.PI / 2, Vector3d.ZAxis, end.Origin);
        var arc = Arc(start, via, end);

        Assert.Multiple(() =>
        {
            Assert.That(Vector3d.VectorAngle(arc.At(0).XAxis, start.XAxis), Is.LessThan(1e-6));
            Assert.That(Vector3d.VectorAngle(arc.At(0.25).XAxis, Vector3d.XAxis), Is.EqualTo(Math.PI / 12).Within(1e-6));
            Assert.That(Vector3d.VectorAngle(arc.At(0.5).XAxis, via.XAxis), Is.LessThan(1e-6));
            Assert.That(Vector3d.VectorAngle(arc.At(1).XAxis, end.XAxis), Is.LessThan(1e-6));
            Assert.That(arc.RotationAngle, Is.EqualTo(Math.PI / 2).Within(1e-6));
        });
    }

    [Test]
    public void ArcRejectsCollinearAndRepeatedPoints()
    {
        Assert.Multiple(() =>
        {
            _ = Assert.Throws<ArgumentException>(() => Arc(At(0, 0, 0), At(50, 0, 0), At(100, 0, 0)));
            _ = Assert.Throws<ArgumentException>(() => Arc(At(0, 0, 0), At(0, 0, 0), At(100, 0, 0)));
            _ = Assert.Throws<ArgumentException>(() => Arc(At(0, 0, 0), At(100, 0, 0), At(100, 0, 0)));
        });
    }

    [Test]
    public void ArcSectionsCoverTheStartToViaAndViaToEndParts()
    {
        var start = At(Radius, 0, 0);
        var via = At(0, Radius, 0);
        var end = At(-Radius, 0, 0);
        _ = via.Rotate(Math.PI / 6, Vector3d.ZAxis, via.Origin);
        _ = end.Rotate(Math.PI / 2, Vector3d.ZAxis, end.Origin);
        var arc = Arc(start, via, end);
        var first = arc.Section(0.0, arc.ViaParameter);
        var second = arc.Section(arc.ViaParameter, 1.0);

        Assert.Multiple(() =>
        {
            Assert.That(arc.ViaParameter, Is.EqualTo(0.5).Within(1e-9));
            Assert.That(first.Length, Is.EqualTo(Radius * Math.PI / 2).Within(1e-9));
            Assert.That(second.Length, Is.EqualTo(Radius * Math.PI / 2).Within(1e-9));
            Assert.That(first.RotationAngle, Is.EqualTo(Math.PI / 6).Within(1e-6));
            Assert.That(second.RotationAngle, Is.EqualTo(Math.PI / 3).Within(1e-6));
            Assert.That(first.At(0).Origin.DistanceTo(start.Origin), Is.LessThan(1e-9));
            Assert.That(first.At(1).Origin.DistanceTo(via.Origin), Is.LessThan(1e-9));
            Assert.That(Vector3d.VectorAngle(first.At(1).XAxis, via.XAxis), Is.LessThan(1e-6));
            Assert.That(second.At(0).Origin.DistanceTo(via.Origin), Is.LessThan(1e-9));
            Assert.That(second.At(1).Origin.DistanceTo(end.Origin), Is.LessThan(1e-9));
            Assert.That(Vector3d.VectorAngle(second.At(1).XAxis, end.XAxis), Is.LessThan(1e-6));
        });
    }

    [Test]
    public void CircularTargetsRequireAnArcPointAndOnlyCircularTargetsAcceptOne()
    {
        Assert.Multiple(() =>
        {
            _ = Assert.Throws<ArgumentException>(() => new CartesianTarget(Plane.WorldXY, motion: Motions.Circular));
            _ = Assert.Throws<ArgumentException>(() => new CartesianTarget(Plane.WorldXY, motion: Motions.Linear, arcPoint: ArcPoints.Via));

            CartesianTarget target = new(Plane.WorldXY, motion: Motions.Circular, arcPoint: ArcPoints.Via);
            var copy = (CartesianTarget)target.WithExternal([]);

            Assert.That(copy.ArcPoint, Is.EqualTo(ArcPoints.Via));
            Assert.That(target.ToString(), Does.Contain("Circular Via"));
        });
    }

    // The two targets of a circular motion, in the order via, end. The arc starts at the target before the via.
    static CartesianTarget[] Circle(Plane via, Plane end, double? speed = null, Zone? zone = null)
    {
        Speed? targetSpeed = speed is { } value ? new(value) : null;

        return
        [
            new(via, motion: Motions.Circular, speed: targetSpeed, zone: zone, arcPoint: ArcPoints.Via),
            new(end, motion: Motions.Circular, speed: targetSpeed, zone: zone, arcPoint: ArcPoints.End)
        ];
    }

    [Test]
    public void ProgramMovesAlongTheArcAtTheProgrammedSpeed()
    {
        var robot = TestRobots.YaskawaIrb120Geometry();
        JointTarget home = new([0, 0.5, 0.3, 0, 0.8, 0]);
        var startPlane = robot.Kinematics([home])[0].Planes[^1];
        var origin = startPlane.Origin;
        const double radius = 20;
        const double speed = 50;
        Point3d center = new(origin.X + radius, origin.Y, origin.Z);

        Plane PlaneAt(double angle)
        {
            Point3d point = new(center.X + radius * Math.Cos(Math.PI + angle), center.Y + radius * Math.Sin(Math.PI + angle), center.Z);
            return new(point, startPlane.XAxis, startPlane.YAxis);
        }

        // The arc starts at the home target, which is at the plane of angle 0.
        var via = PlaneAt(Math.PI / 2);
        var circle = Circle(via, PlaneAt(1.5 * Math.PI), speed);
        Program program = new("Arc", robot, [TestRobots.Toolpath([home, .. circle])]);

        Assert.That(program.Errors, Is.Empty);

        var samples = program.MotionSegments.Select(segment => segment.End.Planes[^1]).ToArray();
        double length = radius * 1.5 * Math.PI;

        Assert.Multiple(() =>
        {
            Assert.That(program.Duration, Is.EqualTo(length / speed).Within(0.05));
            Assert.That(samples, Has.Length.GreaterThan(50));
            Assert.That(samples.Max(sample => Math.Abs(sample.Origin.DistanceTo(center) - radius)), Is.LessThan(1e-3));
            Assert.That(program.Targets[1].Planes[^1].Origin.DistanceTo(via.Origin), Is.LessThan(1e-3));
            Assert.That(program.Targets[2].Planes[^1].Origin.DistanceTo(PlaneAt(1.5 * Math.PI).Origin), Is.LessThan(1e-3));
        });
    }

    [Test]
    public void ProgramRejectsInvalidCircularMotions()
    {
        var robot = TestRobots.YaskawaIrb120Geometry();
        var abb = TestRobots.AbbIrb120();
        JointTarget home = new([0, 0.5, 0.3, 0, 0.8, 0]);
        var plane = robot.Kinematics([home])[0].Planes[^1];
        var circle = Circle(plane, plane);
        var flyBy = Circle(plane, plane, zone: new(10));
        JointTarget flyByHome = new([0, 0.5, 0.3, 0, 0.8, 0], zone: new(10));

        Program first = new("First", robot, [TestRobots.Toolpath(circle[0], circle[1])]);
        Program zone = new("Zone", robot, [TestRobots.Toolpath([home, .. flyBy])]);
        Program previousZone = new("PreviousZone", robot, [TestRobots.Toolpath([flyByHome, .. circle])]);
        Program incomplete = new("Incomplete", robot, [TestRobots.Toolpath(home, circle[0])]);
        Program orphan = new("Orphan", robot, [TestRobots.Toolpath(home, circle[1])]);
        Program unsupported = new("Unsupported", abb, [TestRobots.Toolpath([home, .. circle])]);

        Assert.Multiple(() =>
        {
            Assert.That(first.Errors.Any(error => error.Contains("The first target cannot be the via of a circular motion")), Is.True);
            Assert.That(zone.Errors.Any(error => error.Contains("Fly-by zones are not supported on or before circular motions.")), Is.True);
            Assert.That(previousZone.Errors.Any(error => error.Contains("Fly-by zones are not supported on or before circular motions.")), Is.True);
            Assert.That(incomplete.Errors.Any(error => error.Contains("needs two consecutive targets")), Is.True);
            Assert.That(orphan.Errors.Any(error => error.Contains("needs two consecutive targets")), Is.True);
            Assert.That(unsupported.Errors.Any(error => error.Contains("Circular motion is not supported by")), Is.True);
        });
    }
}
