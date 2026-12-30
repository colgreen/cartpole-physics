using System.Diagnostics;
using System.Numerics;

namespace CartPolePhysics.DoublePole;

/// <summary>
/// Advances a cart with two independently hinged poles using forward Euler.
/// </summary>
/// <typeparam name="T">The floating-point type used for parameters and state.</typeparam>
public class CartDoublePolePhysics<T>
    where T : IFloatingPointIeee754<T>
{
    private protected const int StateSize = 6;
    private protected static T DefaultTau => T.CreateChecked(0.01);

    /// <summary>
    /// The timestep in seconds.
    /// </summary>
    protected readonly T _tau;

    /// <summary>
    /// The backing array for <see cref="State"/>.
    /// </summary>
    protected T[] _state;

    /// <summary>
    /// The equations of motion and physical parameters.
    /// </summary>
    protected readonly CartDoublePoleEquations<T> _equations;

    /// <summary>
    /// Gets the six-element state array that <see cref="Update"/> modifies in place.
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
    /// <para>If you supplied an array to the constructor, this is the same array.
    /// Copy it to preserve a snapshot.</para>
    /// </remarks>
    public T[] State => _state;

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
    /// <param name="state">The six-element array to update in place.</param>
    public CartDoublePolePhysics(T[] state)
        : this(DefaultTau, state)
    {}

    /// <summary>
    /// Starts from the supplied state with the default physical parameters.
    /// </summary>
    /// <param name="tau">Timestep in seconds.</param>
    /// <param name="state">The six-element array to update in place.</param>
    public CartDoublePolePhysics(T tau, T[] state)
        : this(tau, state, new CartDoublePoleEquations<T>())
    {}

    /// <summary>
    /// Starts from the supplied state with the specified physical parameters.
    /// </summary>
    /// <param name="tau">Timestep in seconds.</param>
    /// <param name="state">The six-element array to update in place.</param>
    /// <param name="equations">Equations of motion and physical parameters.</param>
    public CartDoublePolePhysics(T tau, T[] state, CartDoublePoleEquations<T> equations)
    {
        Debug.Assert(state.Length == StateSize);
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
        _equations.CalcAccelerations(_state, f, out T xa, out T thetaa1, out T thetaa2);

        // Euler uses the velocities at the start of the step.
        _state[0] = T.FusedMultiplyAdd(_state[1], _tau, _state[0]);
        _state[2] = T.FusedMultiplyAdd(_state[3], _tau, _state[2]);
        _state[4] = T.FusedMultiplyAdd(_state[5], _tau, _state[4]);

        _state[1] = T.FusedMultiplyAdd(xa, _tau, _state[1]);
        _state[3] = T.FusedMultiplyAdd(thetaa1, _tau, _state[3]);
        _state[5] = T.FusedMultiplyAdd(thetaa2, _tau, _state[5]);
    }
}
