using System.Numerics;
using CartPolePhysics.DoublePole;
using Xunit;

namespace CartPolePhysics.Tests;

public class DoublePoleDampingTests
{
    // Both poles are upright and the applied force is 1 N. Only the short pole is moving.
    // Its hinge moment is 0.004 N m. Equation (50) gives (1 + 0.012) / 1.075.
    const double ExpectedCartAcceleration = 1012.0 / 1075.0;

    readonly record struct Pole(double Mass, double Radius, double Damping, double AngularVelocity, double ExpectedAcceleration);

    static (Pole First, Pole Second) GetPoles(bool swap)
    {
        // Equation (51) gives -1.5 * cart acceleration for the long pole
        // and -3 * (cart acceleration + 0.08) for the short pole.
        var longPole = new Pole(0.1, 0.5, 0.001, 0, -1518.0 / 1075.0);
        var shortPole = new Pole(0.2, 0.25, 0.004, 1, -3294.0 / 1075.0);
        return swap ? (shortPole, longPole) : (longPole, shortPole);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void DoublePrecisionUsesEachPolesPivotDamping(bool swap)
    {
        var (first, second) = GetPoles(swap);
        var equations = new CartDoublePoleEquations<double>(
            g: 9.8, m: first.Mass, m2: second.Mass, m_c: 1.0,
            r: first.Radius, r2: second.Radius, b_p1: first.Damping, b_p2: second.Damping, b_c: 0.1);
        double[] state = [0, 0, 0, first.AngularVelocity, 0, second.AngularVelocity];

        equations.CalcAccelerations(state, 1, out double cart, out double pole1, out double pole2);

        Assert.Equal(ExpectedCartAcceleration, cart, 1e-12);
        Assert.Equal(first.ExpectedAcceleration, pole1, 1e-12);
        Assert.Equal(second.ExpectedAcceleration, pole2, 1e-12);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void SinglePrecisionUsesEachPolesPivotDamping(bool swap)
    {
        var (first, second) = GetPoles(swap);
        var equations = new CartDoublePoleEquations<float>(
            g: 9.8f, m: (float)first.Mass, m2: (float)second.Mass, m_c: 1f,
            r: (float)first.Radius, r2: (float)second.Radius,
            b_p1: (float)first.Damping, b_p2: (float)second.Damping, b_c: 0.1f);
        float[] state = [0, 0, 0, (float)first.AngularVelocity, 0, (float)second.AngularVelocity];

        equations.CalcAccelerations(state, 1, out float cart, out float pole1, out float pole2);

        Assert.Equal(ExpectedCartAcceleration, cart, 1e-6);
        Assert.Equal(first.ExpectedAcceleration, pole1, 1e-6);
        Assert.Equal(second.ExpectedAcceleration, pole2, 1e-6);
    }

    [Theory]
    [InlineData(1)]
    [InlineData(2)]
    public void DoublePrecisionUsesDefaultDampingAtEachPoleAngle(int movingPole)
    {
        CheckDefaultPivotDamping<double>(movingPole, cartTolerance: 1e-12, poleTolerance: 1e-12);
    }

    [Theory]
    [InlineData(1)]
    [InlineData(2)]
    public void SinglePrecisionUsesDefaultDampingAtEachPoleAngle(int movingPole)
    {
        // Rounding pi to float leaves a small gravity term, largest for the short pole.
        CheckDefaultPivotDamping<float>(movingPole, cartTolerance: 1e-6, poleTolerance: 3e-5);
    }

    static void CheckDefaultPivotDamping<T>(int movingPole, double cartTolerance, double poleTolerance)
        where T : IFloatingPointIeee754<T>
    {
        var equations = new CartDoublePoleEquations<T>();
        T[] state = movingPole == 1
            ? [T.Zero, T.Zero, T.Pi, T.One, T.Zero, T.Zero]
            : [T.Zero, T.Zero, T.Zero, T.Zero, T.Pi, T.One];

        // Only the downward pole rotates, at omega = 1 rad/s. Its cosine is -1, so
        // f = 3 b_p omega / (4 r) cancels its pivot contribution in (50).
        T force = T.CreateChecked(movingPole == 1 ? 0.0015 : 0.015);
        equations.CalcAccelerations(state, force, out T cart, out T pole1, out T pole2);

        // With zero cart acceleration, (51) gives -3 b_p omega / (4 m r^2) for the moving pole.
        Assert.Equal(0.0, double.CreateChecked(cart), cartTolerance);
        Assert.Equal(movingPole == 1 ? -0.03 : 0.0, double.CreateChecked(pole1), poleTolerance);
        Assert.Equal(movingPole == 2 ? -30.0 : 0.0, double.CreateChecked(pole2), poleTolerance);
    }

    [Theory]
    [InlineData(1.0, 0.125)]
    [InlineData(-2.0, -0.25)]
    public void DoublePrecisionAppliedForceBalancesCartDrag(double velocity, double force)
    {
        CheckCartDragBalance(velocity, force);
    }

    [Theory]
    [InlineData(1f, 0.125f)]
    [InlineData(-2f, -0.25f)]
    public void SinglePrecisionAppliedForceBalancesCartDrag(float velocity, float force)
    {
        CheckCartDragBalance(velocity, force);
    }

    static void CheckCartDragBalance<T>(T velocity, T force)
        where T : IFloatingPointIeee754<T>
    {
        var equations = new CartDoublePoleEquations<T>(
            g: T.CreateChecked(9.8), m: T.CreateChecked(0.1), m2: T.CreateChecked(0.01), m_c: T.One,
            r: T.CreateChecked(0.5), r2: T.CreateChecked(0.05),
            b_p1: T.CreateChecked(0.001), b_p2: T.CreateChecked(0.001), b_c: T.CreateChecked(0.125));
        T[] state = [T.Zero, velocity, T.Zero, T.Zero, T.Zero, T.Zero];

        // With both poles upright and no rotation, f cancels b_c*xv exactly in (50).
        equations.CalcAccelerations(state, force, out T cart, out T pole1, out T pole2);

        Assert.Equal(T.Zero, cart);
        Assert.Equal(T.Zero, pole1);
        Assert.Equal(T.Zero, pole2);
    }
}
