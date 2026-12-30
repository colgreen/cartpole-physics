using System;
using System.Numerics;
using CartPolePhysics.DoublePole;
using CartPolePhysics.SinglePole;
using Xunit;

namespace CartPolePhysics.Tests;

public class IntegratorTests
{
    // Both the simulation and the independent measurements use these SI inputs.
    const double Gravity = 2.0;
    const double CartMass = 1.0;
    const double Pole1Mass = 0.5;
    const double Pole1HalfLength = 0.5;
    const double Pole2Mass = 0.25;
    const double Pole2HalfLength = 0.25;

    public enum Method { Euler, Heun, RK4 }

    public static TheoryData<Method, int> Cases => new()
    {
        { Method.Euler, 1 },
        { Method.Heun, 1 },
        { Method.RK4, 1 },
        { Method.Euler, 2 },
        { Method.Heun, 2 },
        { Method.RK4, 2 }
    };

    [Theory]
    [MemberData(nameof(Cases))]
    public void UpdateUsesOnlyTheSuppliedSlice(Method method, int poles)
    {
        CheckStateSlice<float>(method, poles);
        CheckStateSlice<double>(method, poles);
    }

    static void CheckStateSlice<T>(Method method, int poles)
        where T : IFloatingPointIeee754<T>
    {
        int length = 2 + 2*poles;
        T[] buffer = new T[length + 2];
        buffer[0] = -T.One;
        buffer[^1] = T.One;
        Memory<T> state = buffer.AsMemory(1, length);
        T tau = T.CreateChecked(0.25);
        var update = CreateStep(method, tau, state);

        // Set the velocity after construction. With no damping or force, only position changes.
        state.Span[1] = T.One;
        T[] expected = (T[])buffer.Clone();
        expected[1] = tau;
        update(T.Zero);
        Assert.Equal(expected, buffer);
    }

    [Theory]
    [MemberData(nameof(Cases))]
    public void ConstantAccelerationDouble(Method method, int poles)
    {
        CheckConstantAcceleration<double>(method, poles, 1e-12);
    }

    [Theory]
    [MemberData(nameof(Cases))]
    public void ConstantAccelerationFloat(Method method, int poles)
    {
        CheckConstantAcceleration<float>(method, poles, 1e-6);
    }

    static void CheckConstantAcceleration<T>(Method method, int poles, double tolerance)
        where T : IFloatingPointIeee754<T>
    {
        // With no damping and each pole at pi/4, acceleration g balances gravity
        // in the angular equations. The required force is total mass times g.
        T angle = T.Pi / T.CreateChecked(4);
        T[] state = new T[2 + 2*poles];
        state[1] = T.CreateChecked(0.5);
        state[2] = angle;
        if(poles == 2)
            state[4] = angle;

        var update = CreateStep(method, T.CreateChecked(0.25), state);
        update(T.CreateChecked(poles == 1 ? 3.0 : 3.5));

        // Euler uses the initial velocity. Heun and RK4 include the acceleration term.
        double expectedPosition = method == Method.Euler ? 0.125 : 0.1875;
        Assert.Equal(expectedPosition, double.CreateChecked(state[0]), tolerance);
        Assert.Equal(1.0, double.CreateChecked(state[1]), tolerance);
        for(int i=2; i < state.Length; i += 2)
        {
            Assert.Equal(Math.PI / 4, double.CreateChecked(state[i]), tolerance);
            Assert.Equal(0.0, double.CreateChecked(state[i+1]), tolerance);
        }
    }

    [Theory]
    [MemberData(nameof(Cases))]
    public void CentreOfMassConvergenceDouble(Method method, int poles)
    {
        CheckCentreOfMassConvergence<double>(method, poles);
    }

    [Theory]
    [MemberData(nameof(Cases))]
    public void CentreOfMassConvergenceFloat(Method method, int poles)
    {
        CheckCentreOfMassConvergence<float>(method, poles);
    }

    static void CheckCentreOfMassConvergence<T>(Method method, int poles)
        where T : IFloatingPointIeee754<T>
    {
        // With no horizontal force and release from rest, the horizontal
        // centre of mass is fixed. Its drift measures integration error.
        var (coarse, fine) = MeasureDrift<T>(method, poles, CentreOfMass);

        // Halving the step should reduce error by roughly 2, 4 or 16.
        // These bounds allow for the finite step sizes and float round-off.
        var (minRatio, maxRatio, maxDrift) = method switch
        {
            Method.Euler => (1.2, 2.5, 0.025),
            Method.Heun => (3.0, 6.0, 0.002),
            Method.RK4 => (8.0, 32.0, 1e-6),
            _ => throw new ArgumentOutOfRangeException(nameof(method))
        };
        Assert.InRange(fine, 0.0, maxDrift);
        Assert.InRange(coarse / fine, minRatio, maxRatio);
    }

    [Theory]
    [MemberData(nameof(Cases))]
    public void EnergyConvergenceDouble(Method method, int poles)
    {
        CheckEnergyConvergence<double>(method, poles);
    }

    [Theory]
    [MemberData(nameof(Cases))]
    public void EnergyConvergenceFloat(Method method, int poles)
    {
        CheckEnergyConvergence<float>(method, poles);
    }

    static void CheckEnergyConvergence<T>(Method method, int poles)
        where T : IFloatingPointIeee754<T>
    {
        // With no applied force or damping, the continuous model conserves energy.
        // These limits on drift (J) and the coarse/fine ratio allow for float rounding.
        var (coarse, fine) = MeasureDrift<T>(method, poles, MechanicalEnergy);
        var (minRatio, maxRatio, maxDrift) = method switch
        {
            Method.Euler => (1.5, 2.5, poles == 1 ? 0.03 : 0.08),
            Method.Heun => (3.0, 8.0, poles == 1 ? 1.5e-4 : 5e-4),
            Method.RK4 => (8.0, 32.0, poles == 1 ? 2e-6 : 5e-6),
            _ => throw new ArgumentOutOfRangeException(nameof(method))
        };
        Assert.InRange(fine, 0.0, maxDrift);
        Assert.InRange(coarse / fine, minRatio, maxRatio);
    }

    static (double Coarse, double Fine) MeasureDrift<T>(
        Method method, int poles, Func<T[], double> measure)
        where T : IFloatingPointIeee754<T>
    {
        return (PeakDrift(8), PeakDrift(16));

        double PeakDrift(int steps)
        {
            T[] state = new T[2 + 2*poles];
            state[2] = T.Pi / T.CreateChecked(4);
            if(poles == 2)
                state[4] = -T.Pi / T.CreateChecked(2);

            var update = CreateStep(method, T.One / T.CreateChecked(steps), state);
            double initial = measure(state);
            double peak = 0.0;
            for(int i=1; i <= steps; i++)
            {
                update(T.Zero);
                // Compare both runs at the same times, every 0.25 s through 1 s.
                if(i % (steps / 4) == 0)
                    peak = Math.Max(peak, Math.Abs(measure(state) - initial));
            }
            return peak;
        }
    }

    static double CentreOfMass<T>(T[] state)
        where T : IFloatingPointIeee754<T>
    {
        // Each pole contributes m*r*sin(theta) relative to the cart.
        double mass = CartMass + Pole1Mass;
        double moment = Pole1Mass * Pole1HalfLength * Math.Sin(double.CreateChecked(state[2]));
        if(state.Length == 6)
        {
            mass += Pole2Mass;
            moment += Pole2Mass * Pole2HalfLength * Math.Sin(double.CreateChecked(state[4]));
        }

        return double.CreateChecked(state[0]) + moment / mass;
    }

    static double MechanicalEnergy<T>(T[] state)
        where T : IFloatingPointIeee754<T>
    {
        // Paper §6.2. Count the cart once and measure each rod's centre velocity relative to the track.
        double v = double.CreateChecked(state[1]);
        double energy = CartMass * v * v / 2;
        energy += PoleEnergy(2, Pole1Mass, Pole1HalfLength);
        if(state.Length == 6)
            energy += PoleEnergy(4, Pole2Mass, Pole2HalfLength);
        return energy;

        double PoleEnergy(int angleIndex, double m, double r)
        {
            double theta = double.CreateChecked(state[angleIndex]);
            double w = double.CreateChecked(state[angleIndex + 1]);
            (double sin, double cos) = Math.SinCos(theta);
            double vx = v + r * w * cos;
            double vy = -r * w * sin;
            double inertia = m * r * r / 3;
            double kinetic = (m*(vx*vx + vy*vy) + inertia*w*w) / 2;
            return kinetic + m * Gravity * r * cos;
        }
    }

    static Action<T> CreateStep<T>(Method method, T tau, Memory<T> state)
        where T : IFloatingPointIeee754<T>
    {
        T g = T.CreateChecked(Gravity);
        T cartMass = T.CreateChecked(CartMass);
        T m = T.CreateChecked(Pole1Mass);
        T r = T.CreateChecked(Pole1HalfLength);

        if(state.Length == 4)
        {
            var equations = new CartSinglePoleEquations<T>(
                g, m, cartMass, r, b_p: T.Zero, b_c: T.Zero);
            CartSinglePolePhysics<T> physics = method switch
            {
                Method.Euler => new CartSinglePolePhysics<T>(tau, state, equations),
                Method.Heun => new CartSinglePolePhysicsRK2<T>(tau, state, equations),
                Method.RK4 => new CartSinglePolePhysicsRK4<T>(tau, state, equations),
                _ => throw new ArgumentOutOfRangeException(nameof(method))
            };
            Assert.True(state.Span == physics.State);
            return physics.Update;
        }
        else
        {
            T m2 = T.CreateChecked(Pole2Mass);
            T r2 = T.CreateChecked(Pole2HalfLength);
            var equations = new CartDoublePoleEquations<T>(
                g, m, m2, cartMass, r, r2, b_p1: T.Zero, b_p2: T.Zero, b_c: T.Zero);
            CartDoublePolePhysics<T> physics = method switch
            {
                Method.Euler => new CartDoublePolePhysics<T>(tau, state, equations),
                Method.Heun => new CartDoublePolePhysicsRK2<T>(tau, state, equations),
                Method.RK4 => new CartDoublePolePhysicsRK4<T>(tau, state, equations),
                _ => throw new ArgumentOutOfRangeException(nameof(method))
            };
            Assert.True(state.Span == physics.State);
            return physics.Update;
        }
    }
}
