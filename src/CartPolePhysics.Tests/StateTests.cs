using System;
using System.Numerics;
using CartPolePhysics.DoublePole;
using CartPolePhysics.SinglePole;
using Xunit;

namespace CartPolePhysics.Tests;

public class StateTests
{
    [Fact]
    public void SinglePolePropertiesShareTheStateSlice()
    {
        CheckSinglePoleProperties<float>();
        CheckSinglePoleProperties<double>();
    }

    static void CheckSinglePoleProperties<T>() where T : IFloatingPointIeee754<T>
    {
        T[] buffer = new T[6];
        T angle = T.CreateChecked(7); // Angles beyond one revolution stay unwrapped.
        var physics = new CartSinglePolePhysicsRK4<T>(buffer.AsMemory(1, 4));
        physics.CartPosition = T.One;
        physics.CartVelocity = -T.One;
        physics.PoleAngle = angle;
        physics.PoleAngularVelocity = -T.Pi;

        T[] expected = [T.Zero, T.One, -T.One, angle, -T.Pi, T.Zero];
        Assert.Equal(expected, buffer);

        buffer[3] = -angle;
        Assert.Equal(-angle, physics.PoleAngle);
        physics.Update(T.Zero);
        Assert.Equal(buffer[1], physics.CartPosition);
        Assert.Equal(buffer[2], physics.CartVelocity);
        Assert.Equal(buffer[3], physics.PoleAngle);
        Assert.Equal(buffer[4], physics.PoleAngularVelocity);
    }

    [Fact]
    public void DoublePolePropertiesShareTheStateSlice()
    {
        CheckDoublePoleProperties<float>();
        CheckDoublePoleProperties<double>();
    }

    static void CheckDoublePoleProperties<T>() where T : IFloatingPointIeee754<T>
    {
        T[] buffer = new T[8];
        T angle = T.CreateChecked(7);
        var physics = new CartDoublePolePhysicsRK2<T>(buffer.AsMemory(1, 6));
        physics.CartPosition = T.One;
        physics.CartVelocity = -T.One;
        physics.Pole1Angle = angle;
        physics.Pole1AngularVelocity = -T.Pi;
        physics.Pole2Angle = -angle;
        physics.Pole2AngularVelocity = T.Pi;

        T[] expected = [T.Zero, T.One, -T.One, angle, -T.Pi, -angle, T.Pi, T.Zero];
        Assert.Equal(expected, buffer);

        physics.State[4] = T.Zero;
        Assert.Equal(T.Zero, physics.Pole2Angle);
        physics.Update(T.Zero);
        Assert.Equal(buffer[1], physics.CartPosition);
        Assert.Equal(buffer[2], physics.CartVelocity);
        Assert.Equal(buffer[3], physics.Pole1Angle);
        Assert.Equal(buffer[4], physics.Pole1AngularVelocity);
        Assert.Equal(buffer[5], physics.Pole2Angle);
        Assert.Equal(buffer[6], physics.Pole2AngularVelocity);
    }

    [Fact]
    public void StateEditsWriteThroughToAdjacentSlices()
    {
        double[] buffer = new double[10];
        var single = new CartSinglePolePhysics<double>(buffer.AsMemory(0, 4));
        var twoPole = new CartDoublePolePhysics<double>(buffer.AsMemory(4, 6));

        single.State[^1] = 1.5;
        twoPole.State[0] = -0.5;
        Assert.Equal(1.5, buffer[3]);
        Assert.Equal(-0.5, buffer[4]);
    }

    [Fact]
    public void SinglePoleRequiresExactlyFourElements()
    {
        CheckSinglePoleLength<float>();
        CheckSinglePoleLength<double>();
    }

    static void CheckSinglePoleLength<T>() where T : IFloatingPointIeee754<T>
    {
        var equations = new CartSinglePoleEquations<T>();
        foreach(var state in InvalidStates<T>(4))
        {
            Assert.Throws<ArgumentException>("state", () => new CartSinglePolePhysics<T>(state));
            Assert.Throws<ArgumentException>("state", () => new CartSinglePolePhysicsRK2<T>(T.One, state));
            Assert.Throws<ArgumentException>("state", () => new CartSinglePolePhysicsRK4<T>(T.One, state, equations));
            Assert.Throws<ArgumentException>("state", () => equations.CalcAccelerations(state.Span, T.Zero, out _, out _));
        }
    }

    [Fact]
    public void DoublePoleRequiresExactlySixElements()
    {
        CheckDoublePoleLength<float>();
        CheckDoublePoleLength<double>();
    }

    static void CheckDoublePoleLength<T>() where T : IFloatingPointIeee754<T>
    {
        var equations = new CartDoublePoleEquations<T>();
        foreach(var state in InvalidStates<T>(6))
        {
            Assert.Throws<ArgumentException>("state", () => new CartDoublePolePhysics<T>(state));
            Assert.Throws<ArgumentException>("state", () => new CartDoublePolePhysicsRK2<T>(T.One, state));
            Assert.Throws<ArgumentException>("state", () => new CartDoublePolePhysicsRK4<T>(T.One, state, equations));
            Assert.Throws<ArgumentException>("state", () => equations.CalcAccelerations(state.Span, T.Zero, out _, out _, out _));
        }
    }

    static Memory<T>[] InvalidStates<T>(int length)
    {
        T[] missing = null!;
        T[] buffer = new T[length + 3];
        return [default, missing, buffer, buffer.AsMemory(1, length - 1), buffer.AsMemory(1, length + 1)];
    }

    [Fact]
    public void ConstructorsRejectNullEquations()
    {
        double[] single = new double[4];
        double[] twoPole = new double[6];
        Assert.Throws<ArgumentNullException>("equations", () => new CartSinglePolePhysics<double>(0.01, single, null!));
        Assert.Throws<ArgumentNullException>("equations", () => new CartSinglePolePhysicsRK2<double>(0.01, single, null!));
        Assert.Throws<ArgumentNullException>("equations", () => new CartSinglePolePhysicsRK4<double>(0.01, single, null!));
        Assert.Throws<ArgumentNullException>("equations", () => new CartDoublePolePhysics<double>(0.01, twoPole, null!));
        Assert.Throws<ArgumentNullException>("equations", () => new CartDoublePolePhysicsRK2<double>(0.01, twoPole, null!));
        Assert.Throws<ArgumentNullException>("equations", () => new CartDoublePolePhysicsRK4<double>(0.01, twoPole, null!));
    }

    [Fact]
    public void AccelerationsMatchForAnArrayAndAnOffsetSpan()
    {
        CheckAccelerations<float>();
        CheckAccelerations<double>();
    }

    static void CheckAccelerations<T>() where T : IFloatingPointIeee754<T>
    {
        T[] buffer = [T.NaN, T.Zero, T.One, T.One, -T.One, -T.One, T.One, T.NaN];
        var single = new CartSinglePoleEquations<T>();
        single.CalcAccelerations(buffer[1..5], T.One, out T xa, out T a);
        single.CalcAccelerations(buffer.AsSpan(1, 4), T.One, out T actualX, out T actualA);
        Assert.Equal((xa, a), (actualX, actualA));

        var twoPole = new CartDoublePoleEquations<T>();
        twoPole.CalcAccelerations(buffer[1..7], T.One, out xa, out a, out T b);
        twoPole.CalcAccelerations(buffer.AsSpan(1, 6), T.One, out actualX, out actualA, out T actualB);
        Assert.Equal((xa, a, b), (actualX, actualA, actualB));
    }

    [Fact]
    public void SharedOutputsPreservePole2AccelerationFloat()
    {
        CheckSharedOutputs<float>();
    }

    [Fact]
    public void SharedOutputsPreservePole2AccelerationDouble()
    {
        CheckSharedOutputs<double>();
    }

    static void CheckSharedOutputs<T>() where T : IFloatingPointIeee754<T>
    {
        var equations = new CartDoublePoleEquations<T>();
        T[] state = new T[6];

        equations.CalcAccelerations(state, T.One, out _, out _, out T expected);
        equations.CalcAccelerations(state, T.One, out T unused, out unused, out T actual);

        // From upright rest, a rightward push accelerates both poles anticlockwise.
        Assert.True(expected < T.Zero);
        Assert.Equal(expected, actual);
    }
}
