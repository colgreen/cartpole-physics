using System;
using System.Numerics;
using static CartPolePhysics.ElementwiseMath;

namespace CartPolePhysics.DoublePole;

/// <summary>
/// Advances a cart with two independently hinged poles using classical fourth-order Runge-Kutta (RK4).
/// </summary>
/// <typeparam name="T">The floating-point type used for parameters and state.</typeparam>
public sealed class CartDoublePolePhysicsRK4<T> : CartDoublePolePhysics<T>
    where T : IFloatingPointIeee754<T>
{
    readonly T _tau_half;

    // Reuse the stage derivatives and trial state across timesteps.
    readonly T[] _k1 = new T[StateSize];
    readonly T[] _k2 = new T[StateSize];
    readonly T[] _k3 = new T[StateSize];
    readonly T[] _k4 = new T[StateSize];
    readonly T[] _s = new T[StateSize];

    /// <inheritdoc cref="CartDoublePolePhysics{T}.CartDoublePolePhysics()"/>
    public CartDoublePolePhysicsRK4()
        : this(new T[StateSize])
    {}

    /// <inheritdoc cref="CartDoublePolePhysics{T}.CartDoublePolePhysics(T)"/>
    public CartDoublePolePhysicsRK4(T tau)
        : this(tau, new T[StateSize])
    {}

    /// <inheritdoc cref="CartDoublePolePhysics{T}.CartDoublePolePhysics(Memory{T})"/>
    public CartDoublePolePhysicsRK4(Memory<T> state)
        : this(DefaultTau, state)
    {}

    /// <inheritdoc cref="CartDoublePolePhysics{T}.CartDoublePolePhysics(T, Memory{T})"/>
    public CartDoublePolePhysicsRK4(T tau, Memory<T> state)
        : this(tau, state, new CartDoublePoleEquations<T>())
    {}

    /// <inheritdoc cref="CartDoublePolePhysics{T}.CartDoublePolePhysics(T, Memory{T}, CartDoublePoleEquations{T})"/>
    public CartDoublePolePhysicsRK4(T tau, Memory<T> state, CartDoublePoleEquations<T> equations)
        : base(tau, state, equations)
    {
        _tau_half = tau / T.CreateChecked(2);
    }

    /// <inheritdoc/>
    /// <remarks>
    /// Combines the four stage derivatives with weights of 1/6, 1/3, 1/3 and 1/6.
    /// </remarks>
    public override void Update(T f)
    {
        Span<T> state = State;
        _equations.CalcDerivative(state, f, _k1);

        MultiplyAdd(_s, state, _k1, _tau_half);
        _equations.CalcDerivative(_s, f, _k2);

        MultiplyAdd(_s, state, _k2, _tau_half);
        _equations.CalcDerivative(_s, f, _k3);

        MultiplyAdd(_s, state, _k3, _tau);
        _equations.CalcDerivative(_s, f, _k4);

        T two = T.CreateChecked(2);
        T six = T.CreateChecked(6);
        for(int i=0; i < StateSize; i++)
            state[i] += (_k1[i] + two*_k2[i] + two*_k3[i] + _k4[i]) * (_tau / six);
    }
}
