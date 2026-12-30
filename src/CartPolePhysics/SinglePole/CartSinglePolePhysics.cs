using System;
using System.Numerics;

namespace CartPolePhysics.SinglePole;

/// <summary>
/// Advances a cart with one pole using forward Euler.
/// </summary>
/// <typeparam name="T">The floating-point type used for parameters and state.</typeparam>
public class CartSinglePolePhysics<T>
    where T : IFloatingPointIeee754<T>
{
    internal const int StateSize = 4;
    private protected static T DefaultTau => T.CreateChecked(0.01);

    readonly Memory<T> _state;

    /// <summary>
    /// The timestep in seconds.
    /// </summary>
    protected readonly T _tau;

    /// <summary>
    /// The equations of motion and physical parameters.
    /// </summary>
    protected readonly CartSinglePoleEquations<T> _equations;

    /// <summary>
    /// Gets the four-element writable span that <see cref="Update"/> modifies in place.
    /// </summary>
    /// <remarks>
    /// <code>
    /// [0] Cart position (m).
    /// [1] Cart velocity (m/s).
    /// [2] Pole angle (rad).
    /// [3] Pole angular velocity (rad/s).
    /// </code>
    /// <para>Cart position and velocity are positive to the right. The angle is measured
    /// from upright. Angle and angular velocity are positive clockwise.</para>
    /// <para>The span refers to the memory supplied at construction. Keep that memory
    /// valid while in use. Call <c>State.ToArray()</c> to take a snapshot.</para>
    /// </remarks>
    public Span<T> State => _state.Span;

    /// <summary>
    /// Gets or sets the cart position in metres, positive to the right.
    /// </summary>
    public T CartPosition
    {
        get => State[0];
        set => State[0] = value;
    }

    /// <summary>
    /// Gets or sets the cart velocity in m/s, positive to the right.
    /// </summary>
    public T CartVelocity
    {
        get => State[1];
        set => State[1] = value;
    }

    /// <summary>
    /// Gets or sets the pole's unwrapped angle in radians, measured clockwise from upright.
    /// </summary>
    public T PoleAngle
    {
        get => State[2];
        set => State[2] = value;
    }

    /// <summary>
    /// Gets or sets the pole's angular velocity in rad/s, positive clockwise.
    /// </summary>
    public T PoleAngularVelocity
    {
        get => State[3];
        set => State[3] = value;
    }

    /// <summary>
    /// Gets the timestep in seconds.
    /// </summary>
    public T Tau => _tau;

    /// <summary>
    /// Starts at upright rest with the default timestep of 0.01 s.
    /// </summary>
    public CartSinglePolePhysics()
        : this(new T[StateSize])
    {}

    /// <summary>
    /// Starts at upright rest with the supplied timestep.
    /// </summary>
    /// <param name="tau">Timestep in seconds.</param>
    public CartSinglePolePhysics(T tau)
        : this(tau, new T[StateSize])
    {}

    /// <summary>
    /// Starts from the supplied state with the default timestep of 0.01 s.
    /// </summary>
    /// <param name="state">The four elements to update in place.</param>
    /// <exception cref="ArgumentException"><paramref name="state"/> must contain exactly four elements.</exception>
    public CartSinglePolePhysics(Memory<T> state)
        : this(DefaultTau, state)
    {}

    /// <summary>
    /// Starts from the supplied state with the default physical parameters.
    /// </summary>
    /// <param name="tau">Timestep in seconds.</param>
    /// <param name="state">The four elements to update in place.</param>
    /// <exception cref="ArgumentException"><paramref name="state"/> must contain exactly four elements.</exception>
    public CartSinglePolePhysics(T tau, Memory<T> state)
        : this(tau, state, new CartSinglePoleEquations<T>())
    {}

    /// <summary>
    /// Starts from the supplied state with the specified physical parameters.
    /// </summary>
    /// <param name="tau">Timestep in seconds.</param>
    /// <param name="state">The four elements to update in place.</param>
    /// <param name="equations">Equations of motion and physical parameters.</param>
    /// <exception cref="ArgumentException"><paramref name="state"/> must contain exactly four elements.</exception>
    /// <exception cref="ArgumentNullException"><paramref name="equations"/> is null.</exception>
    public CartSinglePolePhysics(T tau, Memory<T> state, CartSinglePoleEquations<T> equations)
    {
        StateValidation.CheckLength(state.Length, StateSize, nameof(state));
        ArgumentNullException.ThrowIfNull(equations);

        _tau = tau;
        _state = state;
        _equations = equations;
    }

    /// <summary>
    /// Advances the state by one timestep with a constant horizontal force.
    /// </summary>
    /// <param name="f">Force on the cart (N), positive to the right.</param>
    public virtual void Update(T f)
    {
        Span<T> state = State;
        _equations.CalcAccelerations(state, f, out T xa, out T thetaa);

        // Euler uses the velocities at the start of the step.
        state[0] = T.FusedMultiplyAdd(state[1], _tau, state[0]);
        state[2] = T.FusedMultiplyAdd(state[3], _tau, state[2]);

        state[1] = T.FusedMultiplyAdd(xa, _tau, state[1]);
        state[3] = T.FusedMultiplyAdd(thetaa, _tau, state[3]);
    }
}
