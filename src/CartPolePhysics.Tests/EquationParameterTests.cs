using System;
using System.Numerics;
using CartPolePhysics.DoublePole;
using CartPolePhysics.SinglePole;
using Xunit;

namespace CartPolePhysics.Tests;

public class EquationParameterTests
{
    static T[] InvalidValues<T>() where T : IFloatingPointIeee754<T>
        => [T.Zero, T.NegativeZero, -T.One, T.NaN, T.PositiveInfinity, T.NegativeInfinity];

    [Fact]
    public void SinglePoleRequiresPositiveFiniteMassesAndDistance()
    {
        CheckSinglePole<float>();
        CheckSinglePole<double>();
    }

    static void CheckSinglePole<T>() where T : IFloatingPointIeee754<T>
    {
        static CartSinglePoleEquations<T> Create(T m, T m_c, T r)
            => new(T.One, m, m_c, r, b_p: T.Zero, b_c: T.Zero);

        foreach(T invalid in InvalidValues<T>())
        {
            Assert.Throws<ArgumentOutOfRangeException>("m", () => Create(invalid, T.One, T.One));
            Assert.Throws<ArgumentOutOfRangeException>("m_c", () => Create(T.One, invalid, T.One));
            Assert.Throws<ArgumentOutOfRangeException>("r", () => Create(T.One, T.One, invalid));
        }
    }

    [Fact]
    public void DoublePoleRequiresPositiveFiniteMassesAndDistances()
    {
        CheckDoublePole<float>();
        CheckDoublePole<double>();
    }

    static void CheckDoublePole<T>() where T : IFloatingPointIeee754<T>
    {
        static CartDoublePoleEquations<T> Create(T m, T m2, T m_c, T r, T r2)
            => new(T.One, m, m2, m_c, r, r2, b_p1: T.Zero, b_p2: T.Zero, b_c: T.Zero);

        foreach(T invalid in InvalidValues<T>())
        {
            Assert.Throws<ArgumentOutOfRangeException>("m", () => Create(invalid, T.One, T.One, T.One, T.One));
            Assert.Throws<ArgumentOutOfRangeException>("m2", () => Create(T.One, invalid, T.One, T.One, T.One));
            Assert.Throws<ArgumentOutOfRangeException>("m_c", () => Create(T.One, T.One, invalid, T.One, T.One));
            Assert.Throws<ArgumentOutOfRangeException>("r", () => Create(T.One, T.One, T.One, invalid, T.One));
            Assert.Throws<ArgumentOutOfRangeException>("r2", () => Create(T.One, T.One, T.One, T.One, invalid));
        }
    }
}
