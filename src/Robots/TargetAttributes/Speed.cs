using static System.Math;

namespace Robots;

public class Speed(
    double translation = 100,
    double rotationSpeed = PI,
    double translationExternal = 5000,
    double rotationExternal = PI * 6,
    string? name = null,
    double translationAccel = 2500,
    double axisAccel = 4 * PI,
    double time = 0,
    double? axisSpeed = null,
    double? accelRatio = null,
    double? decelRatio = null)
    : TargetProperty(name), IEquatable<Speed>
{
    public static Speed Default { get; } = new(name: "DefaultSpeed");

    /// <summary>
    /// TCP translation speed in mm/s
    /// </summary>
    public double TranslationSpeed { get; init => field = CheckPositive(value, nameof(TranslationSpeed)); } = CheckPositive(translation, nameof(translation));

    /// <summary>
    /// TCP rotation speed in rad/s
    /// </summary>
    public double RotationSpeed { get; init => field = CheckPositive(value, nameof(RotationSpeed)); } = CheckPositive(rotationSpeed, nameof(rotationSpeed));

    /// <summary>
    /// Translation speed in mm/s
    /// </summary>
    public double TranslationExternal { get; init => field = CheckPositive(value, nameof(TranslationExternal)); } = CheckPositive(translationExternal, nameof(translationExternal));

    /// <summary>
    /// Rotation speed in rad/s
    /// </summary>
    public double RotationExternal { get; init => field = CheckPositive(value, nameof(RotationExternal)); } = CheckPositive(rotationExternal, nameof(rotationExternal));

    /// <summary>
    /// TCP translation acceleration in mm/s²
    /// </summary>
    public double TranslationAccel { get; init => field = CheckPositive(value, nameof(TranslationAccel)); } = CheckPositive(translationAccel, nameof(translationAccel));

    /// <summary>
    /// Axis/joint acceleration in rad/s²
    /// </summary>
    public double AxisAccel { get; init => field = CheckPositive(value, nameof(AxisAccel)); } = CheckPositive(axisAccel, nameof(axisAccel));

    /// <summary>
    /// Optional target duration in seconds
    /// </summary>
    public double Time { get; init => field = CheckNonNegative(value, nameof(Time)); } = CheckNonNegative(time, nameof(time));

    /// <summary>
    /// Speed of the robot axes in percent of their maximum speeds, or null when it is not set.
    /// The simulation applies it to the axes of the robot (not to external axes). The Yaskawa post processor writes it as VJ on joint motions.
    /// </summary>
    public double? AxisSpeed { get; init => field = ValidateAxisSpeed(value); } = ValidateAxisSpeed(axisSpeed);

    /// <summary>
    /// Acceleration ratio of the controller in percent, from 20 to 100, or null when it is not set.
    /// Only the Yaskawa post processor uses it (ACC). The simulation ignores it.
    /// </summary>
    public double? AccelRatio { get; init => field = ValidateRatio(value, nameof(AccelRatio)); } = ValidateRatio(accelRatio, nameof(accelRatio));

    /// <summary>
    /// Deceleration ratio of the controller in percent, from 20 to 100, or null when it is not set.
    /// Only the Yaskawa post processor uses it (DEC). The simulation ignores it.
    /// </summary>
    public double? DecelRatio { get; init => field = ValidateRatio(value, nameof(DecelRatio)); } = ValidateRatio(decelRatio, nameof(decelRatio));

    static double? ValidateAxisSpeed(double? value)
    {
        if (value is { } percent && (!double.IsFinite(percent) || percent <= 0 || percent > 100))
            throw new ArgumentOutOfRangeException(nameof(value), percent, "Axis speed must be greater than 0 and at most 100 percent.");

        return value;
    }

    static double? ValidateRatio(double? value, string name)
    {
        if (value is { } percent && (!double.IsFinite(percent) || percent < 20 || percent > 100))
            throw new ArgumentOutOfRangeException(name, percent, "Acceleration and deceleration ratios must be between 20 and 100 percent.");

        return value;
    }

    public override int GetHashCode()
    {
        HashCode hash = new();
        hash.Add(TranslationSpeed);
        hash.Add(RotationSpeed);
        hash.Add(TranslationExternal);
        hash.Add(RotationExternal);
        hash.Add(TranslationAccel);
        hash.Add(AxisAccel);
        hash.Add(Time);
        hash.Add(AxisSpeed);
        hash.Add(AccelRatio);
        hash.Add(DecelRatio);
        hash.Add(_name);
        return hash.ToHashCode();
    }

    public override bool Equals(object? obj) => obj is Speed other && Equals(other);

    public bool Equals(Speed? other)
    {
        if (other is null)
            return false;

        return TranslationSpeed == other.TranslationSpeed
            && RotationSpeed == other.RotationSpeed
            && TranslationExternal == other.TranslationExternal
            && RotationExternal == other.RotationExternal
            && TranslationAccel == other.TranslationAccel
            && AxisAccel == other.AxisAccel
            && Time == other.Time
            && AxisSpeed == other.AxisSpeed
            && AccelRatio == other.AccelRatio
            && DecelRatio == other.DecelRatio
            && _name == other._name;
    }

    public override string ToString() => HasName
        ? $"Speed ({Name})"
        : $"Speed ({TranslationSpeed:0.#} mm/s)";
}
