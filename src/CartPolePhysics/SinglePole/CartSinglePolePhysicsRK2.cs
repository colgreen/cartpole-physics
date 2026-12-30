using System.Numerics;
using static CartPolePhysics.ElementwiseMath;

namespace CartPolePhysics.SinglePole;

/// <summary>
/// Advances a cart with one pole using Heun's method (RK2).
/// </summary>
/// <typeparam name="T">The floating-point type used for parameters and state.</typeparam>
public sealed class CartSinglePolePhysicsRK2<T> : CartSinglePolePhysics<T>
    where T : IFloatingPointIeee754<T>
{
    // Reuse the stage derivatives and trial state across timesteps.
    readonly T[] _k1 = new T[StateSize];
    readonly T[] _k2 = new T[StateSize];
    readonly T[] _s2 = new T[StateSize];

    /// <inheritdoc cref="CartSinglePolePhysics{T}.CartSinglePolePhysics()"/>
    public CartSinglePolePhysicsRK2()
        : base()
    {}

    /// <inheritdoc cref="CartSinglePolePhysics{T}.CartSinglePolePhysics(T)"/>
    public CartSinglePolePhysicsRK2(T tau)
        : base(tau)
    {}

    /// <inheritdoc cref="CartSinglePolePhysics{T}.CartSinglePolePhysics(T[])"/>
    public CartSinglePolePhysicsRK2(T[] state)
        : base(state)
    {}

    /// <inheritdoc cref="CartSinglePolePhysics{T}.CartSinglePolePhysics(T, T[])"/>
    public CartSinglePolePhysicsRK2(T tau, T[] state)
        : base(tau, state)
    {}

    /// <inheritdoc cref="CartSinglePolePhysics{T}.CartSinglePolePhysics(T, T[], CartSinglePoleEquations{T})"/>
    public CartSinglePolePhysicsRK2(T tau, T[] state, CartSinglePoleEquations<T> equations)
        : base(tau, state, equations)
    {}

    /// <inheritdoc/>
    /// <remarks>
    /// Averages the derivatives at the start of the step and at the endpoint
    /// predicted by forward Euler.
    /// </remarks>
    public override void Update(T f)
    {
        _equations.CalcDerivative(_state, f, _k1);

        MultiplyAdd(_s2, _state, _k1, _tau);
        _equations.CalcDerivative(_s2, f, _k2);

        T half = T.CreateChecked(0.5);
        for(int i=0; i < StateSize; i++)
            _state[i] += (_k1[i] + _k2[i]) * _tau * half;
    }
}
