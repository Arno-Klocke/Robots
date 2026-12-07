using NUnit.Framework;

namespace Robots.Tests;

public class AxisSpeedTests
{
    // Fast TCP limits, so that only the axis speeds limit the simulated motion.
    static Speed FastTcp(double? axisSpeed = null) => new(1e5, 100, axisSpeed: axisSpeed);

    static double Duration(Speed speed)
    {
        var robot = TestRobots.AbbIrb120();
        JointTarget start = new([0, 0, 0, 0, 0, 0], speed: speed);
        JointTarget end = new([1, 0.5, 0.5, 1, 1, 1], speed: speed);
        Program program = new("P", robot, [TestRobots.Toolpath(start, end)]);

        return program.Duration;
    }

    [Test]
    public void SpeedHasNoAxisSpeedByDefault()
    {
        Assert.Multiple(() =>
        {
            Assert.That(Speed.Default.AxisSpeed, Is.Null);
            Assert.That(new Speed(50).AxisSpeed, Is.Null);
        });
    }

    [TestCase(0.0)]
    [TestCase(-5.0)]
    [TestCase(100.1)]
    [TestCase(double.NaN)]
    [TestCase(double.PositiveInfinity)]
    public void AxisSpeedMustBeAboveZeroAndAtMostOneHundred(double percent)
    {
        _ = Assert.Throws<ArgumentOutOfRangeException>(() => _ = new Speed(axisSpeed: percent));
    }

    [Test]
    public void AxisSpeedIsPartOfSpeedEquality()
    {
        Speed unset = new(50);
        Speed half = new(50, axisSpeed: 50);
        Speed otherHalf = new(50, axisSpeed: 50);
        Speed quarter = new(50, axisSpeed: 25);

        Assert.Multiple(() =>
        {
            Assert.That(half, Is.EqualTo(otherHalf));
            Assert.That(half.GetHashCode(), Is.EqualTo(otherHalf.GetHashCode()));
            Assert.That(half, Is.Not.EqualTo(unset));
            Assert.That(half, Is.Not.EqualTo(quarter));
        });
    }

    [Test]
    public void AxisSpeedScalesTheSimulatedAxisTime()
    {
        double full = Duration(FastTcp());
        double explicitFull = Duration(FastTcp(100));
        double half = Duration(FastTcp(50));

        Assert.Multiple(() =>
        {
            Assert.That(full, Is.GreaterThan(0));
            Assert.That(explicitFull, Is.EqualTo(full));
            Assert.That(half, Is.EqualTo(2 * full).Within(1).Percent);
        });
    }
}
