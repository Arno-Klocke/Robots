using Rhino.Geometry;
using static System.Math;
using static Robots.Util;

namespace Robots;

/// <summary>
/// Circular path from a start plane, through a via plane, to an end plane.
/// The origins follow the circle through the three points.
/// The orientation is interpolated from the start to the via orientation, then from the via to the end orientation.
/// </summary>
sealed class CircularArc
{
    const double CollinearTol = 1e-6;

    readonly Plane _start;
    readonly Plane _via;
    readonly Plane _end;
    readonly Func<Plane, Plane, double, Plane> _lerp;
    readonly Point3d _center;
    readonly Vector3d _xAxis;
    readonly Vector3d _yAxis;
    readonly double _viaAngle;
    readonly double _rotationToVia;
    readonly double _rotationFromVia;
    readonly double _from;
    readonly double _to;

    /// <summary>
    /// Radius of the circle in mm.
    /// </summary>
    public double Radius { get; }

    /// <summary>
    /// Angle swept from the start to the end plane of the whole circular motion in radians, between 0 and 2π.
    /// </summary>
    public double Angle { get; }

    /// <summary>
    /// Position of the via plane along the whole arc, between 0 (start) and 1 (end), proportional to the angle swept.
    /// </summary>
    public double ViaParameter => _viaAngle / Angle;

    /// <summary>
    /// Length of the arc in mm. For a section of the arc, only the length of that section.
    /// </summary>
    public double Length => Radius * Angle * (_to - _from);

    /// <summary>
    /// Total tool rotation along the arc in radians: start to via, plus via to end. For a section of the arc, only the rotation of that section.
    /// </summary>
    public double RotationAngle
    {
        get
        {
            double via = ViaParameter;
            return (_rotationToVia * Overlap(_from, _to, 0.0, via) / via)
                + (_rotationFromVia * Overlap(_from, _to, via, 1.0) / (1.0 - via));
        }
    }

    CircularArc(Plane start, Plane via, Plane end, Func<Plane, Plane, double, Plane> lerp, Point3d center, Vector3d xAxis, Vector3d yAxis, double radius, double viaAngle, double angle)
    {
        _start = start;
        _via = via;
        _end = end;
        _lerp = lerp;
        _center = center;
        _xAxis = xAxis;
        _yAxis = yAxis;
        _viaAngle = viaAngle;
        _rotationToVia = GeometryMath.RotationAngle(start, via);
        _rotationFromVia = GeometryMath.RotationAngle(via, end);
        _from = 0.0;
        _to = 1.0;
        Radius = radius;
        Angle = angle;
    }

    CircularArc(CircularArc source, double from, double to)
    {
        _start = source._start;
        _via = source._via;
        _end = source._end;
        _lerp = source._lerp;
        _center = source._center;
        _xAxis = source._xAxis;
        _yAxis = source._yAxis;
        _viaAngle = source._viaAngle;
        _rotationToVia = source._rotationToVia;
        _rotationFromVia = source._rotationFromVia;
        _from = from;
        _to = to;
        Radius = source.Radius;
        Angle = source.Angle;
    }

    /// <summary>
    /// Creates an arc through three planes.
    /// </summary>
    /// <param name="lerp">Orientation interpolation between two planes for a parameter between 0 and 1.</param>
    /// <exception cref="ArgumentException">The points are not distinct or are collinear.</exception>
    public static CircularArc Create(Plane start, Plane via, Plane end, Func<Plane, Plane, double, Plane> lerp)
    {
        var a = via.Origin - start.Origin;
        var b = end.Origin - start.Origin;
        double lengthA = a.Length;
        double lengthB = b.Length;

        if (lengthA <= DistanceTol || lengthB <= DistanceTol || via.Origin.DistanceTo(end.Origin) <= DistanceTol)
            throw new ArgumentException("The start, via and end points of a circular motion must be distinct.");

        var cross = Vector3d.CrossProduct(a, b);
        double crossLength = cross.Length;

        if (crossLength <= CollinearTol * lengthA * lengthB)
            throw new ArgumentException("The start, via and end points of a circular motion must not be collinear.");

        var offset = Vector3d.CrossProduct(a.SquareLength * b - b.SquareLength * a, cross) / (2.0 * cross.SquareLength);
        var center = start.Origin + offset;
        var xAxis = start.Origin - center;
        double radius = xAxis.Length;
        xAxis /= radius;

        // The normal follows the start, via, end order, so the angles grow from the start through the via to the end.
        var yAxis = Vector3d.CrossProduct(cross / crossLength, xAxis);
        double viaAngle = AngleOf(via.Origin, center, xAxis, yAxis);
        double angle = AngleOf(end.Origin, center, xAxis, yAxis);

        if (viaAngle <= 0.0 || viaAngle >= angle)
            throw new ArgumentException("The start, via and end points of a circular motion are not in a valid order.");

        return new(start, via, end, lerp, center, xAxis, yAxis, radius, viaAngle, angle);
    }

    /// <summary>
    /// Part of the whole arc between two positions, each between 0 (start) and 1 (end), proportional to the angle swept.
    /// <see cref="At(double)"/>, <see cref="Length"/> and <see cref="RotationAngle"/> of the section only cover that part.
    /// Used to simulate the start to via and via to end parts of a circular motion as separate segments.
    /// </summary>
    public CircularArc Section(double from, double to)
    {
        from = Clamp(from, 0.0, 1.0);
        to = Clamp(to, 0.0, 1.0);

        return to > from
            ? new(this, from, to)
            : throw new ArgumentException("The end of an arc section must be after its start.");
    }

    /// <summary>
    /// Plane on the arc for a parameter between 0 (start) and 1 (end), proportional to the angle swept.
    /// For a section of the arc, 0 and 1 are the start and the end of that section.
    /// </summary>
    public Plane At(double t)
    {
        double angle = (_from + (Clamp(t, 0.0, 1.0) * (_to - _from))) * Angle;
        var origin = _center + Radius * (Cos(angle) * _xAxis + Sin(angle) * _yAxis);

        var orientation = angle <= _viaAngle
            ? _lerp(_start, _via, angle / _viaAngle)
            : _lerp(_via, _end, (angle - _viaAngle) / (Angle - _viaAngle));

        return orientation.WithOrigin(origin);
    }

    static double Overlap(double from, double to, double otherFrom, double otherTo) =>
        Max(0.0, Min(to, otherTo) - Max(from, otherFrom));

    static double AngleOf(Point3d point, Point3d center, Vector3d xAxis, Vector3d yAxis)
    {
        var vector = point - center;
        double angle = Atan2(vector * yAxis, vector * xAxis);
        return angle < 0.0 ? angle + PI2 : angle;
    }
}
