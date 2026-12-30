using System.Numerics;
using static CartPolePhysics.ElementwiseMath;

namespace CartPolePhysics.DoublePole;

/// <summary>
/// Advances a cart with two independently hinged poles using Heun's method (RK2).
/// </summary>
/// <typeparam name="T">The floating-point type used for parameters and state.</typeparam>
public sealed class CartDoublePolePhysicsRK2<T> : CartDoublePolePhysics<T>
    where T : IFloatingPointIeee754<T>
{
    // Reuse the stage derivatives and trial state across timesteps.
    readonly T[] _k1 = new T[StateSize];
    readonly T[] _k2 = new T[StateSize];
    readonly T[] _s2 = new T[StateSize];

    /// <inheritdoc cref="CartDoublePolePhysics{T}.CartDoublePolePhysics()"/>
    public CartDoublePolePhysicsRK2()
        : base()
    {}

    /// <inheritdoc cref="CartDoublePolePhysics{T}.CartDoublePolePhysics(T)"/>
    public CartDoublePolePhysicsRK2(T tau)
        : base(tau)
    {}

    /// <inheritdoc cref="CartDoublePolePhysics{T}.CartDoublePolePhysics(T[])"/>
    public CartDoublePolePhysicsRK2(T[] state)
        : base(state)
    {}

    /// <inheritdoc cref="CartDoublePolePhysics{T}.CartDoublePolePhysics(T, T[])"/>
    public CartDoublePolePhysicsRK2(T tau, T[] state)
        : base(tau, state)
    {}

    /// <inheritdoc cref="CartDoublePolePhysics{T}.CartDoublePolePhysics(T, T[], CartDoublePoleEquations{T})"/>
    public CartDoublePolePhysicsRK2(T tau, T[] state, CartDoublePoleEquations<T> equations)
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
