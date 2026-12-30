using System;
using System.Numerics;

namespace CartPolePhysics.DoublePole;

/// <summary>
/// Advances a cart with two independently hinged poles using forward Euler.
/// </summary>
/// <typeparam name="T">The floating-point type used for parameters and state.</typeparam>
public class CartDoublePolePhysics<T>
    where T : IFloatingPointIeee754<T>
{
    internal const int StateSize = 6;
    private protected static T DefaultTau => T.CreateChecked(0.01);

    readonly Memory<T> _state;

    /// <summary>
    /// The timestep in seconds.
    /// </summary>
    protected readonly T _tau;

    /// <summary>
    /// The equations of motion and physical parameters.
    /// </summary>
    protected readonly CartDoublePoleEquations<T> _equations;

    /// <summary>
    /// Gets the six-element writable span that <see cref="Update"/> modifies in place.
    /// </summary>
    /// <remarks>
    /// <code>
    /// [0] Cart position (m).
    /// [1] Cart velocity (m/s).
    /// [2] Pole 1 angle (rad).
    /// [3] Pole 1 angular velocity (rad/s).
    /// [4] Pole 2 angle (rad).
    /// [5] Pole 2 angular velocity (rad/s).
    /// </code>
    /// <para>Cart position and velocity are positive to the right. Both angles are measured
    /// from upright. Angles and angular velocities are positive clockwise.</para>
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
    /// Gets or sets pole 1's unwrapped angle in radians, measured clockwise from upright.
    /// </summary>
    public T Pole1Angle
    {
        get => State[2];
        set => State[2] = value;
    }

    /// <summary>
    /// Gets or sets pole 1's angular velocity in rad/s, positive clockwise.
    /// </summary>
    public T Pole1AngularVelocity
    {
        get => State[3];
        set => State[3] = value;
    }

    /// <summary>
    /// Gets or sets pole 2's unwrapped angle in radians, measured clockwise from upright.
    /// </summary>
    public T Pole2Angle
    {
        get => State[4];
        set => State[4] = value;
    }

    /// <summary>
    /// Gets or sets pole 2's angular velocity in rad/s, positive clockwise.
    /// </summary>
    public T Pole2AngularVelocity
    {
        get => State[5];
        set => State[5] = value;
    }

    /// <summary>
    /// Gets the timestep in seconds.
    /// </summary>
    public T Tau => _tau;

    /// <summary>
    /// Starts at upright rest with the default timestep of 0.01 s.
    /// </summary>
    public CartDoublePolePhysics()
        : this(new T[StateSize])
    {}

    /// <summary>
    /// Starts at upright rest with the supplied timestep.
    /// </summary>
    /// <param name="tau">Timestep in seconds.</param>
    public CartDoublePolePhysics(T tau)
        : this(tau, new T[StateSize])
    {}

    /// <summary>
    /// Starts from the supplied state with the default timestep of 0.01 s.
    /// </summary>
    /// <param name="state">The six elements to update in place.</param>
    /// <exception cref="ArgumentException"><paramref name="state"/> must contain exactly six elements.</exception>
    public CartDoublePolePhysics(Memory<T> state)
        : this(DefaultTau, state)
    {}

    /// <summary>
    /// Starts from the supplied state with the default physical parameters.
    /// </summary>
    /// <param name="tau">Timestep in seconds.</param>
    /// <param name="state">The six elements to update in place.</param>
    /// <exception cref="ArgumentException"><paramref name="state"/> must contain exactly six elements.</exception>
    public CartDoublePolePhysics(T tau, Memory<T> state)
        : this(tau, state, new CartDoublePoleEquations<T>())
    {}

    /// <summary>
    /// Starts from the supplied state with the specified physical parameters.
    /// </summary>
    /// <param name="tau">Timestep in seconds.</param>
    /// <param name="state">The six elements to update in place.</param>
    /// <param name="equations">Equations of motion and physical parameters.</param>
    /// <exception cref="ArgumentException"><paramref name="state"/> must contain exactly six elements.</exception>
    /// <exception cref="ArgumentNullException"><paramref name="equations"/> is null.</exception>
    public CartDoublePolePhysics(T tau, Memory<T> state, CartDoublePoleEquations<T> equations)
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
        _equations.CalcAccelerations(state, f, out T xa, out T thetaa1, out T thetaa2);

        // Euler uses the velocities at the start of the step.
        state[0] = T.FusedMultiplyAdd(state[1], _tau, state[0]);
        state[2] = T.FusedMultiplyAdd(state[3], _tau, state[2]);
        state[4] = T.FusedMultiplyAdd(state[5], _tau, state[4]);

        state[1] = T.FusedMultiplyAdd(xa, _tau, state[1]);
        state[3] = T.FusedMultiplyAdd(thetaa1, _tau, state[3]);
        state[5] = T.FusedMultiplyAdd(thetaa2, _tau, state[5]);
    }
}
