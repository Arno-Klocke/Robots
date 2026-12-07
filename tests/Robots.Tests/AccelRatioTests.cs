using NUnit.Framework;

namespace Robots.Tests;

public class AccelRatioTests
{
    [Test]
    public void SpeedHasNoRatiosByDefault()
    {
        Assert.Multiple(() =>
        {
            Assert.That(Speed.Default.AccelRatio, Is.Null);
            Assert.That(Speed.Default.DecelRatio, Is.Null);
        });
    }

    [TestCase(19.9)]
    [TestCase(0.0)]
    [TestCase(-5.0)]
    [TestCase(100.1)]
    [TestCase(double.NaN)]
    [TestCase(double.PositiveInfinity)]
    public void RatiosMustBeBetweenTwentyAndOneHundred(double percent)
    {
        Assert.Multiple(() =>
        {
            _ = Assert.Throws<ArgumentOutOfRangeException>(() => _ = new Speed(accelRatio: percent));
            _ = Assert.Throws<ArgumentOutOfRangeException>(() => _ = new Speed(decelRatio: percent));
        });
    }

    [TestCase(20.0)]
    [TestCase(60.0)]
    [TestCase(100.0)]
    public void RatiosInRangeAreAccepted(double percent)
    {
        Speed speed = new(accelRatio: percent, decelRatio: percent);

        Assert.Multiple(() =>
        {
            Assert.That(speed.AccelRatio, Is.EqualTo(percent));
            Assert.That(speed.DecelRatio, Is.EqualTo(percent));
        });
    }

    [Test]
    public void RatiosArePartOfSpeedEquality()
    {
        Speed unset = new(50);
        Speed a = new(50, accelRatio: 30, decelRatio: 40);
        Speed b = new(50, accelRatio: 30, decelRatio: 40);
        Speed otherAccel = new(50, accelRatio: 31, decelRatio: 40);
        Speed otherDecel = new(50, accelRatio: 30, decelRatio: 41);

        Assert.Multiple(() =>
        {
            Assert.That(a, Is.EqualTo(b));
            Assert.That(a.GetHashCode(), Is.EqualTo(b.GetHashCode()));
            Assert.That(a, Is.Not.EqualTo(unset));
            Assert.That(a, Is.Not.EqualTo(otherAccel));
            Assert.That(a, Is.Not.EqualTo(otherDecel));
        });
    }

    [Test]
    public void RatiosDoNotChangeTheSimulatedDuration()
    {
        static double Duration(Speed speed)
        {
            var robot = TestRobots.AbbIrb120();
            JointTarget start = new([0, 0, 0, 0, 0, 0], speed: speed);
            JointTarget end = new([1, 0.5, 0.5, 1, 1, 1], speed: speed);
            Program program = new("P", robot, [TestRobots.Toolpath(start, end)]);

            return program.Duration;
        }

        Assert.That(Duration(new Speed(1e5, 100, accelRatio: 20, decelRatio: 20)), Is.EqualTo(Duration(new Speed(1e5, 100))));
    }
}
