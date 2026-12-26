// Copyright (c) .NET Foundation and Contributors (https://dotnetfoundation.org/ & https://stride3d.net)
// Distributed under the MIT license. See the LICENSE.md file in the project root for more information.

using System.Numerics;
using System.Runtime.CompilerServices;
using BepuPhysics;
using BepuPhysics.Constraints;
using BepuUtilities;
using BepuUtilities.Memory;
using static BepuUtilities.GatherScatter;

namespace Stride.BepuPhysics.Systems.Characters;

/// <summary>
/// What the legs of a body do on a support: a spring along the normal of the support holds the body at its height, and a motor in the plane of the support drives its velocity.
/// </summary>
internal record struct LegsSupportData
{
    /// <summary> Packed orthonormal basis of the support: Y is its normal, X and Z span its plane </summary>
    public Quaternion SurfaceBasis;
    /// <summary> World space offset from the center of the body to the point of the support </summary>
    public Vector3 OffsetFromBody;
    /// <summary> World space offset from the center of the supporting body to the point of the support, unused on a static support </summary>
    public Vector3 OffsetFromSupport;
    /// <summary> Velocity the motor gives the body relative to the support at the point, along the X and Z axes of the basis </summary>
    public Vector2 TargetVelocity;
    /// <summary> Maximum force of the motor </summary>
    public float MaximumTractionForce;
    /// <summary> How far the body is below its height along the normal, negative when it is above </summary>
    public float HeightError;
    /// <summary> Undamped frequency of the spring, times 2 * PI </summary>
    public float SpringAngularFrequency;
    /// <summary> Twice the ratio of the damping of the spring to its critical damping </summary>
    public float SpringTwiceDampingRatio;
    /// <summary> Maximum speed away from the support that the spring asks for to remove a positive <see cref="HeightError"/> </summary>
    public float MaximumRiseSpeed;
    /// <summary> Maximum force of the spring away from the support </summary>
    public float MaximumPushForce;
    /// <summary> Maximum force of the spring toward the support </summary>
    public float MaximumPullForce;
    /// <summary> The motor takes the supporting body as no lighter than the mass of the body divided by this, unused on a static support </summary>
    public float MaximumSupportMassRatio;

    public readonly void WriteFirst(ref LegsSupportPrestep target)
    {
        QuaternionWide.WriteFirst(SurfaceBasis, ref target.SurfaceBasis);
        Vector3Wide.WriteFirst(OffsetFromBody, ref target.OffsetFromBody);
        Vector3Wide.WriteFirst(OffsetFromSupport, ref target.OffsetFromSupport);
        Vector2Wide.WriteFirst(TargetVelocity, ref target.TargetVelocity);
        GetFirst(ref target.MaximumTractionForce) = MaximumTractionForce;
        GetFirst(ref target.HeightError) = HeightError;
        GetFirst(ref target.Spring.AngularFrequency) = SpringAngularFrequency;
        GetFirst(ref target.Spring.TwiceDampingRatio) = SpringTwiceDampingRatio;
        GetFirst(ref target.MaximumRiseSpeed) = MaximumRiseSpeed;
        GetFirst(ref target.MaximumPushForce) = MaximumPushForce;
        GetFirst(ref target.MaximumPullForce) = MaximumPullForce;
        GetFirst(ref target.MaximumSupportMassRatio) = MaximumSupportMassRatio;
    }

    public static void ReadFirst(ref LegsSupportPrestep source, out LegsSupportData data)
    {
        QuaternionWide.ReadFirst(source.SurfaceBasis, out data.SurfaceBasis);
        Vector3Wide.ReadFirst(source.OffsetFromBody, out data.OffsetFromBody);
        Vector3Wide.ReadFirst(source.OffsetFromSupport, out data.OffsetFromSupport);
        Vector2Wide.ReadFirst(source.TargetVelocity, out data.TargetVelocity);
        data.MaximumTractionForce = GetFirst(ref source.MaximumTractionForce);
        data.HeightError = GetFirst(ref source.HeightError);
        data.SpringAngularFrequency = GetFirst(ref source.Spring.AngularFrequency);
        data.SpringTwiceDampingRatio = GetFirst(ref source.Spring.TwiceDampingRatio);
        data.MaximumRiseSpeed = GetFirst(ref source.MaximumRiseSpeed);
        data.MaximumPushForce = GetFirst(ref source.MaximumPushForce);
        data.MaximumPullForce = GetFirst(ref source.MaximumPullForce);
        data.MaximumSupportMassRatio = GetFirst(ref source.MaximumSupportMassRatio);
    }
}

/// <summary>
/// Description of the legs of a body on a static support.
/// </summary>
internal struct StaticLegsSupportConstraint : IOneBodyConstraintDescription<StaticLegsSupportConstraint>
{
    public LegsSupportData Data;

    public static int ConstraintTypeId => StaticLegsSupportTypeProcessor.BatchTypeId;

    public static Type TypeProcessorType => typeof(StaticLegsSupportTypeProcessor);

    public static TypeProcessor CreateTypeProcessor() => new StaticLegsSupportTypeProcessor();

    public readonly void ApplyDescription(ref TypeBatch batch, int bundleIndex, int innerIndex)
    {
        Data.WriteFirst(ref GetOffsetInstance(ref Buffer<LegsSupportPrestep>.Get(ref batch.PrestepData, bundleIndex), innerIndex));
    }

    public static void BuildDescription(ref TypeBatch batch, int bundleIndex, int innerIndex, out StaticLegsSupportConstraint description)
    {
        LegsSupportData.ReadFirst(ref GetOffsetInstance(ref Buffer<LegsSupportPrestep>.Get(ref batch.PrestepData, bundleIndex), innerIndex), out description.Data);
    }
}

/// <summary>
/// Description of the legs of a body on a support that is a body, which takes the opposite of every force.
/// </summary>
internal struct DynamicLegsSupportConstraint : ITwoBodyConstraintDescription<DynamicLegsSupportConstraint>
{
    public LegsSupportData Data;

    public static int ConstraintTypeId => DynamicLegsSupportTypeProcessor.BatchTypeId;

    public static Type TypeProcessorType => typeof(DynamicLegsSupportTypeProcessor);

    public static TypeProcessor CreateTypeProcessor() => new DynamicLegsSupportTypeProcessor();

    public readonly void ApplyDescription(ref TypeBatch batch, int bundleIndex, int innerIndex)
    {
        Data.WriteFirst(ref GetOffsetInstance(ref Buffer<LegsSupportPrestep>.Get(ref batch.PrestepData, bundleIndex), innerIndex));
    }

    public static void BuildDescription(ref TypeBatch batch, int bundleIndex, int innerIndex, out DynamicLegsSupportConstraint description)
    {
        LegsSupportData.ReadFirst(ref GetOffsetInstance(ref Buffer<LegsSupportPrestep>.Get(ref batch.PrestepData, bundleIndex), innerIndex), out description.Data);
    }
}

/// <summary>
/// AOSOA formatted bundle of <see cref="LegsSupportData"/>.
/// </summary>
internal struct LegsSupportPrestep
{
    public QuaternionWide SurfaceBasis;
    public Vector3Wide OffsetFromBody;
    public Vector3Wide OffsetFromSupport;
    public Vector2Wide TargetVelocity;
    public Vector<float> MaximumTractionForce;
    public Vector<float> HeightError;
    public SpringSettingsWide Spring;
    public Vector<float> MaximumRiseSpeed;
    public Vector<float> MaximumPushForce;
    public Vector<float> MaximumPullForce;
    public Vector<float> MaximumSupportMassRatio;
}

internal struct LegsSupportAccumulatedImpulse
{
    /// <summary> Along the X and Z axes of the basis </summary>
    public Vector2Wide Traction;
    /// <summary> Along the normal, positive away from the support </summary>
    public Vector<float> Spring;
}

/// <summary>
/// The rows shared by the two forms of the constraint. A is the body on legs and B its support; a static support is a B without inverse inertia or velocity.
/// </summary>
internal static class LegsSupportRows
{
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void ComputeJacobians(in LegsSupportPrestep prestep, out Matrix3x3Wide basis,
        out Matrix2x3Wide tractionAngularA, out Matrix2x3Wide tractionAngularB, out Vector3Wide springAngularA, out Vector3Wide springAngularB)
    {
        // The linear jacobians are the axes of the basis for A and their opposites for B
        Matrix3x3Wide.CreateFromQuaternion(prestep.SurfaceBasis, out basis);
        Vector3Wide.CrossWithoutOverlap(prestep.OffsetFromBody, basis.X, out tractionAngularA.X);
        Vector3Wide.CrossWithoutOverlap(prestep.OffsetFromBody, basis.Z, out tractionAngularA.Y);
        Vector3Wide.CrossWithoutOverlap(prestep.OffsetFromBody, basis.Y, out springAngularA);
        Vector3Wide.CrossWithoutOverlap(basis.X, prestep.OffsetFromSupport, out tractionAngularB.X);
        Vector3Wide.CrossWithoutOverlap(basis.Z, prestep.OffsetFromSupport, out tractionAngularB.Y);
        Vector3Wide.CrossWithoutOverlap(basis.Y, prestep.OffsetFromSupport, out springAngularB);
    }

    /// <summary>
    /// The scale the traction rows apply to the inverse inertia of B, which keeps the ratio of the mass of A to the mass of B under its limit.
    /// </summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static Vector<float> GetTractionInertiaScaleB(in LegsSupportPrestep prestep, in BodyInertiaWide inertiaA, in BodyInertiaWide inertiaB)
    {
        return Vector.Min(Vector<float>.One, prestep.MaximumSupportMassRatio * inertiaA.InverseMass / Vector.Max(inertiaB.InverseMass, new Vector<float>(1e-30f)));
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void ApplyTractionImpulse(in Matrix3x3Wide basis, in Matrix2x3Wide angularA, in Matrix2x3Wide angularB, in Vector2Wide impulse,
        in BodyInertiaWide inertiaA, in BodyInertiaWide inertiaB, in Vector<float> inertiaScaleB, ref BodyVelocityWide velocityA, ref BodyVelocityWide velocityB)
    {
        Vector3Wide.Scale(basis.X, impulse.X, out var linearX);
        Vector3Wide.Scale(basis.Z, impulse.Y, out var linearZ);
        Vector3Wide.Add(linearX, linearZ, out var linear);
        Vector3Wide.Scale(linear, inertiaA.InverseMass, out var linearChangeA);
        Vector3Wide.Add(velocityA.Linear, linearChangeA, out velocityA.Linear);
        Vector3Wide.Scale(linear, inertiaB.InverseMass * inertiaScaleB, out var negatedLinearChangeB);
        Vector3Wide.Subtract(velocityB.Linear, negatedLinearChangeB, out velocityB.Linear);

        Matrix2x3Wide.Transform(impulse, angularA, out var angularImpulseA);
        Symmetric3x3Wide.TransformWithoutOverlap(angularImpulseA, inertiaA.InverseInertiaTensor, out var angularChangeA);
        Vector3Wide.Add(velocityA.Angular, angularChangeA, out velocityA.Angular);
        Matrix2x3Wide.Transform(impulse, angularB, out var angularImpulseB);
        Symmetric3x3Wide.TransformWithoutOverlap(angularImpulseB, inertiaB.InverseInertiaTensor, out var angularChangeB);
        Vector3Wide.Scale(angularChangeB, inertiaScaleB, out angularChangeB);
        Vector3Wide.Add(velocityB.Angular, angularChangeB, out velocityB.Angular);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void ApplySpringImpulse(in Matrix3x3Wide basis, in Vector3Wide angularA, in Vector3Wide angularB, in Vector<float> impulse,
        in BodyInertiaWide inertiaA, in BodyInertiaWide inertiaB, ref BodyVelocityWide velocityA, ref BodyVelocityWide velocityB)
    {
        Vector3Wide.Scale(basis.Y, impulse, out var linear);
        Vector3Wide.Scale(linear, inertiaA.InverseMass, out var linearChangeA);
        Vector3Wide.Add(velocityA.Linear, linearChangeA, out velocityA.Linear);
        Vector3Wide.Scale(linear, inertiaB.InverseMass, out var negatedLinearChangeB);
        Vector3Wide.Subtract(velocityB.Linear, negatedLinearChangeB, out velocityB.Linear);

        Vector3Wide.Scale(angularA, impulse, out var angularImpulseA);
        Symmetric3x3Wide.TransformWithoutOverlap(angularImpulseA, inertiaA.InverseInertiaTensor, out var angularChangeA);
        Vector3Wide.Add(velocityA.Angular, angularChangeA, out velocityA.Angular);
        Vector3Wide.Scale(angularB, impulse, out var angularImpulseB);
        Symmetric3x3Wide.TransformWithoutOverlap(angularImpulseB, inertiaB.InverseInertiaTensor, out var angularChangeB);
        Vector3Wide.Add(velocityB.Angular, angularChangeB, out velocityB.Angular);
    }

    public static void WarmStart(in BodyInertiaWide inertiaA, in BodyInertiaWide inertiaB, ref LegsSupportPrestep prestep, ref LegsSupportAccumulatedImpulse accumulatedImpulses,
        ref BodyVelocityWide velocityA, ref BodyVelocityWide velocityB)
    {
        ComputeJacobians(prestep, out var basis, out var tractionAngularA, out var tractionAngularB, out var springAngularA, out var springAngularB);
        var inertiaScaleB = GetTractionInertiaScaleB(prestep, inertiaA, inertiaB);
        ApplyTractionImpulse(basis, tractionAngularA, tractionAngularB, accumulatedImpulses.Traction, inertiaA, inertiaB, inertiaScaleB, ref velocityA, ref velocityB);
        ApplySpringImpulse(basis, springAngularA, springAngularB, accumulatedImpulses.Spring, inertiaA, inertiaB, ref velocityA, ref velocityB);
    }

    public static void Solve(in BodyInertiaWide inertiaA, in BodyInertiaWide inertiaB, float dt, ref LegsSupportPrestep prestep, ref LegsSupportAccumulatedImpulse accumulatedImpulses,
        ref BodyVelocityWide velocityA, ref BodyVelocityWide velocityB)
    {
        ComputeJacobians(prestep, out var basis, out var tractionAngularA, out var tractionAngularB, out var springAngularA, out var springAngularB);
        var dtWide = new Vector<float>(dt);

        // Traction: a velocity motor in the plane of the support, its force limited in length
        var inertiaScaleB = GetTractionInertiaScaleB(prestep, inertiaA, inertiaB);

        Vector2Wide tractionLinearA;
        Vector3Wide.Dot(basis.X, velocityA.Linear, out tractionLinearA.X);
        Vector3Wide.Dot(basis.Z, velocityA.Linear, out tractionLinearA.Y);
        Matrix2x3Wide.TransformByTransposeWithoutOverlap(velocityA.Angular, tractionAngularA, out var tractionAngularVelocityA);
        Vector2Wide negatedTractionLinearB;
        Vector3Wide.Dot(basis.X, velocityB.Linear, out negatedTractionLinearB.X);
        Vector3Wide.Dot(basis.Z, velocityB.Linear, out negatedTractionLinearB.Y);
        Matrix2x3Wide.TransformByTransposeWithoutOverlap(velocityB.Angular, tractionAngularB, out var tractionAngularVelocityB);
        Vector2Wide.Add(tractionLinearA, tractionAngularVelocityA, out var tractionVelocity);
        Vector2Wide.Subtract(tractionVelocity, negatedTractionLinearB, out tractionVelocity);
        Vector2Wide.Add(tractionVelocity, tractionAngularVelocityB, out tractionVelocity);

        Symmetric3x3Wide.MatrixSandwich(tractionAngularA, inertiaA.InverseInertiaTensor, out var inverseTractionEffectiveMass);
        Symmetric3x3Wide.MatrixSandwich(tractionAngularB, inertiaB.InverseInertiaTensor, out var tractionAngularContributionB);
        var tractionLinearContribution = inertiaA.InverseMass + inertiaB.InverseMass * inertiaScaleB;
        inverseTractionEffectiveMass.XX += tractionAngularContributionB.XX * inertiaScaleB + tractionLinearContribution;
        inverseTractionEffectiveMass.YX += tractionAngularContributionB.YX * inertiaScaleB;
        inverseTractionEffectiveMass.YY += tractionAngularContributionB.YY * inertiaScaleB + tractionLinearContribution;
        Symmetric2x2Wide.InvertWithoutOverlap(inverseTractionEffectiveMass, out var tractionEffectiveMass);

        Vector2Wide.Subtract(prestep.TargetVelocity, tractionVelocity, out var tractionVelocityChange);
        Symmetric2x2Wide.TransformWithoutOverlap(tractionVelocityChange, tractionEffectiveMass, out var tractionImpulse);

        var previousTraction = accumulatedImpulses.Traction;
        Vector2Wide.Add(accumulatedImpulses.Traction, tractionImpulse, out accumulatedImpulses.Traction);
        Vector2Wide.Length(accumulatedImpulses.Traction, out var tractionMagnitude);
        var tractionScale = Vector.Min(Vector<float>.One, prestep.MaximumTractionForce * dtWide / Vector.Max(new Vector<float>(1e-16f), tractionMagnitude));
        Vector2Wide.Scale(accumulatedImpulses.Traction, tractionScale, out accumulatedImpulses.Traction);
        Vector2Wide.Subtract(accumulatedImpulses.Traction, previousTraction, out tractionImpulse);

        ApplyTractionImpulse(basis, tractionAngularA, tractionAngularB, tractionImpulse, inertiaA, inertiaB, inertiaScaleB, ref velocityA, ref velocityB);

        // Spring: a soft row along the normal. It asks for the speed that removes the height error, so its push never leaves the body with more speed than that
        Vector3Wide.Dot(basis.Y, velocityA.Linear, out var springLinearA);
        Vector3Wide.Dot(velocityA.Angular, springAngularA, out var springAngularVelocityA);
        Vector3Wide.Dot(basis.Y, velocityB.Linear, out var negatedSpringLinearB);
        Vector3Wide.Dot(velocityB.Angular, springAngularB, out var springAngularVelocityB);
        var springVelocity = springLinearA + springAngularVelocityA - negatedSpringLinearB + springAngularVelocityB;

        Symmetric3x3Wide.VectorSandwich(springAngularA, inertiaA.InverseInertiaTensor, out var springAngularContributionA);
        Symmetric3x3Wide.VectorSandwich(springAngularB, inertiaB.InverseInertiaTensor, out var springAngularContributionB);
        var inverseSpringEffectiveMass = springAngularContributionA + springAngularContributionB + inertiaA.InverseMass + inertiaB.InverseMass;

        SpringSettingsWide.ComputeSpringiness(prestep.Spring, dt, out var positionErrorToVelocity, out var effectiveMassCFMScale, out var softnessImpulseScale);
        var biasVelocity = Vector.Min(prestep.HeightError * positionErrorToVelocity, prestep.MaximumRiseSpeed);
        var springImpulse = (biasVelocity - springVelocity) * effectiveMassCFMScale / inverseSpringEffectiveMass - accumulatedImpulses.Spring * softnessImpulseScale;

        var previousSpring = accumulatedImpulses.Spring;
        accumulatedImpulses.Spring = Vector.Min(prestep.MaximumPushForce * dtWide, Vector.Max(-prestep.MaximumPullForce * dtWide, accumulatedImpulses.Spring + springImpulse));
        springImpulse = accumulatedImpulses.Spring - previousSpring;

        ApplySpringImpulse(basis, springAngularA, springAngularB, springImpulse, inertiaA, inertiaB, ref velocityA, ref velocityB);
    }

    /// <summary>
    /// The game measures the height error once per step: between substeps it follows the velocity of the body relative to its support along the normal.
    /// </summary>
    public static void IncrementallyUpdateForSubstep(in Vector<float> dt, in BodyVelocityWide velocityA, in BodyVelocityWide velocityB, ref LegsSupportPrestep prestep)
    {
        Vector3Wide.CrossWithoutOverlap(velocityA.Angular, prestep.OffsetFromBody, out var angularA);
        Vector3Wide.Add(angularA, velocityA.Linear, out var pointVelocityA);
        Vector3Wide.CrossWithoutOverlap(velocityB.Angular, prestep.OffsetFromSupport, out var angularB);
        Vector3Wide.Add(angularB, velocityB.Linear, out var pointVelocityB);
        Vector3Wide.Subtract(pointVelocityA, pointVelocityB, out var relativeVelocity);
        Vector3Wide.Dot(QuaternionWide.TransformUnitY(prestep.SurfaceBasis), relativeVelocity, out var riseVelocity);
        prestep.HeightError -= riseVelocity * dt;
    }
}

internal struct StaticLegsSupportFunctions : IOneBodyConstraintFunctions<LegsSupportPrestep, LegsSupportAccumulatedImpulse>
{
    public static void WarmStart(in Vector3Wide positionA, in QuaternionWide orientationA, in BodyInertiaWide inertiaA, ref LegsSupportPrestep prestep, ref LegsSupportAccumulatedImpulse accumulatedImpulses, ref BodyVelocityWide velocityA)
    {
        BodyVelocityWide velocityB = default;
        LegsSupportRows.WarmStart(inertiaA, default, ref prestep, ref accumulatedImpulses, ref velocityA, ref velocityB);
    }

    public static void Solve(in Vector3Wide positionA, in QuaternionWide orientationA, in BodyInertiaWide inertiaA, float dt, float inverseDt, ref LegsSupportPrestep prestep, ref LegsSupportAccumulatedImpulse accumulatedImpulses, ref BodyVelocityWide velocityA)
    {
        BodyVelocityWide velocityB = default;
        LegsSupportRows.Solve(inertiaA, default, dt, ref prestep, ref accumulatedImpulses, ref velocityA, ref velocityB);
    }

    public static bool RequiresIncrementalSubstepUpdates => true;

    public static void IncrementallyUpdateForSubstep(in Vector<float> dt, in BodyVelocityWide velocityA, ref LegsSupportPrestep prestep)
    {
        LegsSupportRows.IncrementallyUpdateForSubstep(dt, velocityA, default, ref prestep);
    }
}

internal struct DynamicLegsSupportFunctions : ITwoBodyConstraintFunctions<LegsSupportPrestep, LegsSupportAccumulatedImpulse>
{
    public static void WarmStart(in Vector3Wide positionA, in QuaternionWide orientationA, in BodyInertiaWide inertiaA, in Vector3Wide positionB, in QuaternionWide orientationB, in BodyInertiaWide inertiaB, ref LegsSupportPrestep prestep, ref LegsSupportAccumulatedImpulse accumulatedImpulses, ref BodyVelocityWide velocityA, ref BodyVelocityWide velocityB)
    {
        LegsSupportRows.WarmStart(inertiaA, inertiaB, ref prestep, ref accumulatedImpulses, ref velocityA, ref velocityB);
    }

    public static void Solve(in Vector3Wide positionA, in QuaternionWide orientationA, in BodyInertiaWide inertiaA, in Vector3Wide positionB, in QuaternionWide orientationB, in BodyInertiaWide inertiaB, float dt, float inverseDt, ref LegsSupportPrestep prestep, ref LegsSupportAccumulatedImpulse accumulatedImpulses, ref BodyVelocityWide velocityA, ref BodyVelocityWide velocityB)
    {
        LegsSupportRows.Solve(inertiaA, inertiaB, dt, ref prestep, ref accumulatedImpulses, ref velocityA, ref velocityB);
    }

    public static bool RequiresIncrementalSubstepUpdates => true;

    public static void IncrementallyUpdateForSubstep(in Vector<float> dt, in BodyVelocityWide velocityA, in BodyVelocityWide velocityB, ref LegsSupportPrestep prestep)
    {
        LegsSupportRows.IncrementallyUpdateForSubstep(dt, velocityA, velocityB, ref prestep);
    }
}

internal class StaticLegsSupportTypeProcessor : OneBodyTypeProcessor<LegsSupportPrestep, LegsSupportAccumulatedImpulse, StaticLegsSupportFunctions, AccessAll, AccessAll>
{
    public static readonly int BatchTypeId = BatchId<StaticLegsSupportTypeProcessor>.Id;
}

internal class DynamicLegsSupportTypeProcessor : TwoBodyTypeProcessor<LegsSupportPrestep, LegsSupportAccumulatedImpulse, DynamicLegsSupportFunctions, AccessAll, AccessAll, AccessAll, AccessAll>
{
    public static readonly int BatchTypeId = BatchId<DynamicLegsSupportTypeProcessor>.Id;
}
