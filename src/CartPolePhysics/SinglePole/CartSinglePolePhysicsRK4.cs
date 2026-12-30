using System;
using System.Numerics;
using static CartPolePhysics.ElementwiseMath;

namespace CartPolePhysics.SinglePole;

/// <summary>
/// Advances a cart with one pole using classical fourth-order Runge-Kutta (RK4).
/// </summary>
/// <typeparam name="T">The floating-point type used for parameters and state.</typeparam>
public sealed class CartSinglePolePhysicsRK4<T> : CartSinglePolePhysics<T>
    where T : IFloatingPointIeee754<T>
{
    readonly T _tau_half;

    // Reuse the stage derivatives and trial state across timesteps.
    readonly T[] _k1 = new T[StateSize];
    readonly T[] _k2 = new T[StateSize];
    readonly T[] _k3 = new T[StateSize];
    readonly T[] _k4 = new T[StateSize];
    readonly T[] _s = new T[StateSize];

    /// <inheritdoc cref="CartSinglePolePhysics{T}.CartSinglePolePhysics()"/>
    public CartSinglePolePhysicsRK4()
        : this(new T[StateSize])
    {}

    /// <inheritdoc cref="CartSinglePolePhysics{T}.CartSinglePolePhysics(T)"/>
    public CartSinglePolePhysicsRK4(T tau)
        : this(tau, new T[StateSize])
    {}

    /// <inheritdoc cref="CartSinglePolePhysics{T}.CartSinglePolePhysics(Memory{T})"/>
    public CartSinglePolePhysicsRK4(Memory<T> state)
        : this(DefaultTau, state)
    {}

    /// <inheritdoc cref="CartSinglePolePhysics{T}.CartSinglePolePhysics(T, Memory{T})"/>
    public CartSinglePolePhysicsRK4(T tau, Memory<T> state)
        : this(tau, state, new CartSinglePoleEquations<T>())
    {}

    /// <inheritdoc cref="CartSinglePolePhysics{T}.CartSinglePolePhysics(T, Memory{T}, CartSinglePoleEquations{T})"/>
    public CartSinglePolePhysicsRK4(T tau, Memory<T> state, CartSinglePoleEquations<T> equations)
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
