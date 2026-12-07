using Xunit;
using DoubleEquations = CartPolePhysics.DoublePole.DoublePrecision.CartDoublePoleEquations;
using SingleEquations = CartPolePhysics.DoublePole.SinglePrecision.CartDoublePoleEquations;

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
        var equations = new DoubleEquations(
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
        var equations = new SingleEquations(
            g: 9.8f, m: (float)first.Mass, m2: (float)second.Mass, m_c: 1f,
            r: (float)first.Radius, r2: (float)second.Radius,
            b_p1: (float)first.Damping, b_p2: (float)second.Damping, b_c: 0.1f);
        float[] state = [0, 0, 0, (float)first.AngularVelocity, 0, (float)second.AngularVelocity];

        equations.CalcAccelerations(state, 1, out float cart, out float pole1, out float pole2);

        Assert.Equal(ExpectedCartAcceleration, cart, 1e-6);
        Assert.Equal(first.ExpectedAcceleration, pole1, 1e-6);
        Assert.Equal(second.ExpectedAcceleration, pole2, 1e-6);
    }
}
