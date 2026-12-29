using System;
using System.Diagnostics;

namespace CartPolePhysics.DoublePole.SinglePrecision;

/// <summary>
/// Represents the cart-pole physical model (with two poles); providing a model state update method
/// that employs Euler's method to project to the state at the next timestep.
/// </summary>
public class CartDoublePolePhysics
{
    /// <summary>
    /// The timestep increment, e.g. 0.01 for 10 millisecond increments.
    /// </summary>
    protected readonly float _tau = 0.01f;

    /// <summary>
    /// The backing array for <see cref="State"/>.
    /// </summary>
    protected float[] _state;

    /// <summary>
    /// The equations of motion for the cart and both poles.
    /// </summary>
    protected readonly CartDoublePoleEquations _equations;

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
    public float[] State => _state;

    /// <summary>
    /// The timestep increment, e.g. 0.01 for 10 millisecond increments.
    /// </summary>
    public float Tau => _tau;

    /// <summary>
    /// Construct with the model defaults.
    /// </summary>
    public CartDoublePolePhysics()
    {
        _state = new float[6];
        _equations = new CartDoublePoleEquations();
    }

    /// <summary>
    /// Construct with the provided model update timestep increment (tau).
    /// </summary>
    /// <param name="tau">The timestep increment, e.g. 0.01 for 10 millisecond increments.</param>
    public CartDoublePolePhysics(float tau)
    {
        _tau = tau;
        _state = new float[6];
        _equations = new CartDoublePoleEquations();
    }

    /// <summary>
    /// Construct with the provided initial model state.
    /// </summary>
    /// <param name="state">The cart-pole model state variables.</param>
    public CartDoublePolePhysics(float[] state)
    {
        Debug.Assert(state.Length == 6);
        _state = state;
        _equations = new CartDoublePoleEquations();
    }

    /// <summary>
    /// Construct with the provided model update timestep increment (tau), and initial model state.
    /// </summary>
    /// <param name="tau">The timestep increment, e.g. 0.01 for 10 millisecond increments.</param>
    /// <param name="state">The cart-pole model state variables.</param>
    public CartDoublePolePhysics(float tau, float[] state)
    {
        Debug.Assert(state.Length == 6);
        _tau = tau;
        _state = state;
        _equations = new CartDoublePoleEquations();
    }

    /// <summary>
    /// Construct with the provided model update timestep increment (tau), initial model state, and equations of motion and parameters.
    /// </summary>
    /// <param name="tau">The timestep increment, e.g. 0.01 for 10 millisecond increments.</param>
    /// <param name="state">The cart-pole model state variables.</param>
    /// <param name="equations">The model equations of motion, and parameters.</param>
    public CartDoublePolePhysics(
        float tau,
        float[] state,
        CartDoublePoleEquations equations)
    {
        Debug.Assert(state.Length == 6);
        _tau = tau;
        _state = state;
        _equations = equations;
    }

    /// <summary>
    /// Update the model state. I.e. move the state forward by one timestep.
    /// </summary>
    /// <param name="f">The external horizontal force applied to the cart.</param>
    /// <remarks>This implementation of Update() uses Euler's method, this is somewhat inaccurate especially for larger timesteps.</remarks>
    public virtual void Update(float f)
    {
        _equations.CalcAccelerations(_state, f, out float xa, out float thetaa1, out float thetaa2);

        // Update cart and pole positions based on current cart and pole velocities.
        _state[0] = MathF.FusedMultiplyAdd(_state[1], _tau, _state[0]);
        _state[2] = MathF.FusedMultiplyAdd(_state[3], _tau, _state[2]);
        _state[4] = MathF.FusedMultiplyAdd(_state[5], _tau, _state[4]);

        // Update cart and pole velocities at next timestep based on current cart and pole accelerations.
        _state[1] = MathF.FusedMultiplyAdd(xa, _tau, _state[1]);
        _state[3] = MathF.FusedMultiplyAdd(thetaa1, _tau, _state[3]);
        _state[5] = MathF.FusedMultiplyAdd(thetaa2, _tau, _state[5]);
    }
}
