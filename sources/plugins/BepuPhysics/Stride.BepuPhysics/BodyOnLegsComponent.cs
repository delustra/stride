// Copyright (c) .NET Foundation and Contributors (https://dotnetfoundation.org/ & https://stride3d.net)
// Distributed under the MIT license. See the LICENSE.md file in the project root for more information.

using System.Diagnostics;
using System.Numerics;
using BepuPhysics;
using BepuPhysics.Collidables;
using BepuUtilities;
using BepuUtilities.Memory;
using Stride.BepuPhysics.Systems.Characters;
using Stride.Core;
using Stride.Engine;
using NRigidPose = BepuPhysics.RigidPose;

namespace Stride.BepuPhysics;

/// <summary>
/// A body that its legs hold over a support the game gives it, instead of resting on the ground through its collider.
/// </summary>
/// <remarks>
/// Each simulation step, the game probes the ground under the body and writes the result to <see cref="Support"/>, and the velocity it wants to <see cref="TargetVelocity"/>.
/// A spring along the normal of the support then holds the body at its height, and a motor in the plane of the support drives its velocity.
/// A support that is a body takes the opposite of every force.
/// </remarks>
[ComponentCategory("Physics - Bepu")]
public class BodyOnLegsComponent : BodyComponent
{
    private LegsSupport? _support;
    private ConstraintHandle? _constraint;
    /// <summary> The second body of <see cref="_constraint"/>, null when the constraint is on a static support </summary>
    private BodyComponent? _constraintSupport;
    private LegsSupportData _constraintData;
    private float _legsFrequency = 3f;

    /// <summary> Undamped frequency of the spring that holds the body at its height, in oscillations per second </summary>
    /// <exception cref="ArgumentOutOfRangeException">The value is not finite and greater than zero</exception>
    public float LegsFrequency
    {
        get => _legsFrequency;
        set
        {
            value.ValidateGreaterThanZeroFinite(this);
            _legsFrequency = value;
        }
    }

    /// <summary> Ratio of the damping of the spring to its critical damping </summary>
    public float LegsDampingRatio { get; set; } = 1f;

    /// <summary> Maximum force of the spring away from the support </summary>
    public float MaximumPushForce { get; set; } = 1000f;

    /// <summary> Maximum force of the spring toward the support </summary>
    public float MaximumPullForce { get; set; } = 1000f;

    /// <summary> Maximum speed away from the support that the spring gives the body to bring it up to its height </summary>
    public float MaximumRiseSpeed { get; set; } = float.MaxValue;

    /// <summary> Maximum force the legs apply along the support to reach <see cref="TargetVelocity"/> </summary>
    public float MaximumTractionForce { get; set; } = 200f;

    /// <summary> Maximum force the legs apply along a support of the kind <see cref="LegsSupportKind.Hold"/>, in place of <see cref="MaximumTractionForce"/> </summary>
    public float MaximumHoldForce { get; set; } = 200f;

    /// <summary>
    /// Maximum ratio of the mass of this body to the mass of the body it stands on, as the traction sees it.
    /// </summary>
    /// <remarks>
    /// The traction takes a lighter support as if it had the mass of this body divided by this value, so a walk on a light body does not throw it away.
    /// The spring always uses the true masses.
    /// </remarks>
    public float MaximumSupportMassRatio { get; set; } = float.MaxValue;

    /// <summary>
    /// What the body stands on, null when its legs touch nothing.
    /// </summary>
    /// <remarks>
    /// It is a measure the game takes for one simulation step: write it every step, from <see cref="Components.ISimulationUpdate.SimulationUpdate"/> or before it.
    /// A support whose collidable is not in the simulation of this body counts as none.
    /// A sleeping body stays asleep while the same value is written again, and wakes up when the value changes.
    /// </remarks>
    /// <exception cref="ArgumentException">The collidable is null or this body, or the normal is not of length one</exception>
    [DataMemberIgnore]
    public LegsSupport? Support
    {
        get => _support;
        set
        {
            if (value is { } support)
            {
                if (support.Collidable is null)
                    throw new ArgumentException($"The support of {this} must have a collidable", nameof(value));
                if (ReferenceEquals(support.Collidable, this))
                    throw new ArgumentException($"{this} cannot stand on itself", nameof(value));
                if ((MathF.Abs(support.Normal.LengthSquared() - 1f) <= 1e-3f) == false)
                    throw new ArgumentException($"The normal of the support of {this} must be of length one", nameof(value));
            }

            _support = value;
        }
    }

    /// <summary>
    /// The velocity the legs give the body relative to its support, in world space. Only its part in the plane of the support is used.
    /// </summary>
    /// <remarks>
    /// The body does not fall asleep while this is not zero.
    /// </remarks>
    [DataMemberIgnore]
    public Vector3 TargetVelocity { get; set; }

    /// <summary>
    /// The force the legs applied to the body at the end of the last simulation step, in world space; zero when they had no support.
    /// </summary>
    [DataMemberIgnore]
    public Vector3 SupportForce { get; private set; }

    public BodyOnLegsComponent()
    {
        RotationLocked = true;
    }

    /// <summary>
    /// Changes the velocity of the body by <paramref name="velocityChange"/>; when <see cref="Support"/> is a body, it takes the opposite impulse at the point of the support.
    /// </summary>
    /// <remarks>
    /// Wakes both bodies up. It does not change <see cref="Support"/>: give the next steps a support of the kind <see cref="LegsSupportKind.PushOnly"/>, or none, for the body to leave the ground.
    /// </remarks>
    public void Jump(Vector3 velocityChange)
    {
        if (BodyReference is not { } body)
            return;

        body.Awake = true;
        body.Velocity.Linear += velocityChange;

        float inverseMass = body.LocalInertia.InverseMass;
        if (inverseMass > 0 && _support is { Collidable: BodyComponent { BodyReference: { } supportBody } supportComponent } support && ReferenceEquals(supportComponent.Simulation, Simulation))
        {
            supportBody.Awake = true;
            supportBody.ApplyImpulse(velocityChange / -inverseMass, support.Point - supportBody.Pose.Position);
        }
    }

    /// <summary>
    /// Brings the constraint of the legs in line with <see cref="Support"/> and the other properties, called before each step of the simulation.
    /// </summary>
    internal void UpdateLegs()
    {
        Debug.Assert(Simulation is not null && BodyReference is not null);

        var solver = Simulation.Simulation.Solver;
        var body = BodyReference.Value;

        // A negative threshold keeps the body awake, whatever its speed
        bool driven = TargetVelocity != Vector3.Zero;
        body.Activity.SleepThreshold = driven ? -1f : SleepThreshold;

        var constraint = TryGetConstraint(solver);

        // A body without mass takes no force
        if (_support is not { } support || ReferenceEquals(support.Collidable.Simulation, Simulation) == false || body.LocalInertia.InverseMass <= 0)
        {
            if (constraint is { } unsupported)
                solver.Remove(unsupported);
            else if (driven)
                body.Awake = true;
            _constraint = null;
            return;
        }

        var supportComponent = support.Collidable as BodyComponent;

        LegsSupportData data;
        QuaternionEx.GetQuaternionBetweenNormalizedVectors(Vector3.UnitY, support.Normal, out data.SurfaceBasis);
        Matrix3x3.CreateFromQuaternion(data.SurfaceBasis, out var basis);
        data.OffsetFromBody = support.Point - body.Pose.Position;
        data.OffsetFromSupport = supportComponent is null ? default : support.Point - supportComponent.BodyReference!.Value.Pose.Position;
        data.TargetVelocity = new Vector2(Vector3.Dot(basis.X, TargetVelocity), Vector3.Dot(basis.Z, TargetVelocity));
        data.MaximumTractionForce = support.Kind == LegsSupportKind.Hold ? MaximumHoldForce : MaximumTractionForce;
        data.HeightError = support.HeightError;
        data.SpringAngularFrequency = LegsFrequency * MathF.Tau;
        data.SpringTwiceDampingRatio = LegsDampingRatio * 2f;
        data.MaximumRiseSpeed = MaximumRiseSpeed;
        data.MaximumPushForce = support.Kind == LegsSupportKind.Hold ? 0f : MaximumPushForce;
        data.MaximumPullForce = support.Kind == LegsSupportKind.Stand ? MaximumPullForce : 0f;
        data.MaximumSupportMassRatio = supportComponent is null ? 0f : MaximumSupportMassRatio;

        if (constraint is { } current && ReferenceEquals(_constraintSupport, supportComponent))
        {
            // A body at rest that the game measures again gets the same data, which leaves it asleep
            if (body.Awake)
                ApplyDescription(solver, current, data, wake: false);
            else if (driven || data != _constraintData)
                ApplyDescription(solver, current, data, wake: true);
        }
        else
        {
            if (constraint is { } previous)
                solver.Remove(previous);

            _constraint = supportComponent is null
                ? solver.Add(body.Handle, new StaticLegsSupportConstraint { Data = data })
                : solver.Add(body.Handle, supportComponent.BodyReference!.Value.Handle, new DynamicLegsSupportConstraint { Data = data });
            _constraintSupport = supportComponent;
        }

        _constraintData = data;
    }

    /// <summary>
    /// Reads <see cref="SupportForce"/> from the constraint, called after each step of the simulation.
    /// </summary>
    internal void ReadSupportForce(float substepDuration)
    {
        Debug.Assert(Simulation is not null && BodyReference is not null);

        var solver = Simulation.Simulation.Solver;
        if (TryGetConstraint(solver) is not { } constraint)
        {
            SupportForce = default;
            return;
        }

        // The legs of a sleeping body carry it with the force of its last step
        if (BodyReference.Value.Awake == false)
            return;

        var reference = solver.GetConstraintReference(constraint);
        BundleIndexing.GetBundleIndices(reference.IndexInTypeBatch, out var bundleIndex, out var innerIndex);
        ref var impulses = ref GatherScatter.GetOffsetInstance(ref Buffer<LegsSupportAccumulatedImpulse>.Get(ref reference.TypeBatch.AccumulatedImpulses, bundleIndex), innerIndex);

        Matrix3x3.CreateFromQuaternion(_constraintData.SurfaceBasis, out var basis);
        var impulse = basis.X * impulses.Traction.X[0] + basis.Y * impulses.Spring[0] + basis.Z * impulses.Traction.Y[0];
        SupportForce = impulse / substepDuration;
    }

    private void ApplyDescription(Solver solver, ConstraintHandle constraint, in LegsSupportData data, bool wake)
    {
        if (_constraintSupport is null)
        {
            var description = new StaticLegsSupportConstraint { Data = data };
            if (wake)
                solver.ApplyDescription(constraint, description);
            else
                solver.ApplyDescriptionWithoutWaking(constraint, description);
        }
        else
        {
            var description = new DynamicLegsSupportConstraint { Data = data };
            if (wake)
                solver.ApplyDescription(constraint, description);
            else
                solver.ApplyDescriptionWithoutWaking(constraint, description);
        }
    }

    /// <summary>
    /// Returns the constraint this component added, unless the simulation removed it since, which it does when a body of the constraint leaves or when all of them become kinematic.
    /// </summary>
    private ConstraintHandle? TryGetConstraint(Solver solver)
    {
        if (_constraint is not { } constraint || BodyReference is not { } body || solver.ConstraintExists(constraint) == false)
            return null;

        // The handle may now belong to another constraint. Only this component adds one of these types with this body as the first one
        int typeId = _constraintSupport is null ? StaticLegsSupportConstraint.ConstraintTypeId : DynamicLegsSupportConstraint.ConstraintTypeId;
        if (solver.HandleToConstraint[constraint.Value].TypeId != typeId)
            return null;

        ref var connections = ref body.Constraints;
        for (int i = 0; i < connections.Count; i++)
        {
            if (connections[i].ConnectingConstraintHandle == constraint && connections[i].BodyIndexInConstraint == 0)
                return constraint;
        }

        return null;
    }

    /// <inheritdoc cref="CollidableComponent.AttachInner"/>
    protected override void AttachInner(NRigidPose pose, BodyInertia shapeInertia, TypedIndex shapeIndex)
    {
        base.AttachInner(pose, shapeInertia, shapeIndex);

        Debug.Assert(Simulation is not null);
        Simulation.BodiesOnLegs.Add(this);
    }

    /// <inheritdoc cref="CollidableComponent.DetachInner"/>
    protected override void DetachInner()
    {
        Debug.Assert(Simulation is not null);
        Simulation.BodiesOnLegs.Remove(this);
        // The simulation removes the constraint with the body
        _constraint = null;

        base.DetachInner();
    }
}
