using System.Diagnostics;
using System.Numerics;

namespace CartPolePhysics.SinglePole;

/// <summary>
/// Advances a cart with one pole using forward Euler.
/// </summary>
/// <typeparam name="T">The floating-point type used for parameters and state.</typeparam>
public class CartSinglePolePhysics<T>
    where T : IFloatingPointIeee754<T>
{
    private protected const int StateSize = 4;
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
    protected readonly CartSinglePoleEquations<T> _equations;

    /// <summary>
    /// Gets the four-element state array that <see cref="Update"/> modifies in place.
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
    /// <param name="state">The four-element array to update in place.</param>
    public CartSinglePolePhysics(T[] state)
        : this(DefaultTau, state)
    {}

    /// <summary>
    /// Starts from the supplied state with the default physical parameters.
    /// </summary>
    /// <param name="tau">Timestep in seconds.</param>
    /// <param name="state">The four-element array to update in place.</param>
    public CartSinglePolePhysics(T tau, T[] state)
        : this(tau, state, new CartSinglePoleEquations<T>())
    {}

    /// <summary>
    /// Starts from the supplied state with the specified physical parameters.
    /// </summary>
    /// <param name="tau">Timestep in seconds.</param>
    /// <param name="state">The four-element array to update in place.</param>
    /// <param name="equations">Equations of motion and physical parameters.</param>
    public CartSinglePolePhysics(T tau, T[] state, CartSinglePoleEquations<T> equations)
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
        _equations.CalcAccelerations(_state, f, out T xa, out T thetaa);

        // Euler uses the velocities at the start of the step.
        _state[0] = T.FusedMultiplyAdd(_state[1], _tau, _state[0]);
        _state[2] = T.FusedMultiplyAdd(_state[3], _tau, _state[2]);

        _state[1] = T.FusedMultiplyAdd(xa, _tau, _state[1]);
        _state[3] = T.FusedMultiplyAdd(thetaa, _tau, _state[3]);
    }
}
