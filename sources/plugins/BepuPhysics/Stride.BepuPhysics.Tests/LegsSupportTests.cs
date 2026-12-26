// Copyright (c) .NET Foundation and Contributors (https://dotnetfoundation.org/ & https://stride3d.net)
// Distributed under the MIT license. See the LICENSE.md file in the project root for more information.

using System;
using System.Numerics;
using Stride.BepuPhysics.Definitions.Colliders;
using Stride.Engine;
using Stride.Graphics.Regression;
using Stride.Heightfield;
using Xunit;

namespace Stride.BepuPhysics.Tests
{
    public class LegsSupportTests : GameTestBase
    {
        private const float Mass = 80f;
        private const float Gravity = 9.8f;
        private const float Weight = Mass * Gravity;
        private const float Height = 1f;

        /// <summary> How far under its height the spring of <see cref="AddBodyOnLegs"/> carries a weight at rest </summary>
        private static readonly float Sag = Gravity / MathF.Pow(3f * MathF.Tau, 2f);

        [Fact]
        public static void HoldsHeightOverPlane()
        {
            Run(game =>
            {
                var ground = AddGround(game);
                var legs = AddBodyOnLegs(game, new Vector3(0, Height, 0));
                var simulation = legs.Simulation!;

                for (int i = 0; i < 120; i++)
                {
                    StandOnGround(legs, ground);
                    simulation.Update(simulation.FixedTimeStep);
                }

                Assert.Equal(Height - Sag, legs.Position.Y, 0.001f);
                Assert.Equal(0f, legs.LinearVelocity.Y, 0.001f);
                Assert.Equal(Weight, legs.SupportForce.Y, Weight * 0.005f);

                // Without a support the legs carry nothing
                legs.Support = null;
                simulation.Update(simulation.FixedTimeStep);
                Assert.Equal(Vector3.Zero, legs.SupportForce);
                Assert.True(legs.LinearVelocity.Y < 0f);
            });
        }

        [Fact]
        public static void HoldsHeightOverHeightfield()
        {
            Run(game =>
            {
                var terrain = new StaticComponent { Collider = new HeightfieldCollider { Source = new HeightfieldTests.HeightfieldSourceTest(new Hills(), 32, 33) } };
                game.SceneSystem.SceneInstance.RootScene.Entities.Add(new Entity { terrain });

                var start = new Vector3(6.03f, 0, 14.11f);
                start.Y = Hills.HeightAt(start.X, start.Z) + Height;
                var legs = AddBodyOnLegs(game, start);
                var simulation = legs.Simulation!;

                float maxClearanceError = 0, maxNormalStep = 0;
                Vector3 previousNormal = default;
                for (int i = 0; i < 240; i++)
                {
                    // The plane under the body, from a ray under its center and four around it, as a game would probe it
                    const float radius = 0.18f;
                    var down = new Vector3(0, -1, 0);
                    var position = legs.Position;
                    var origin = position - new Vector3(0, 0.35f, 0);
                    Assert.True(simulation.RayCast(origin, down, 10, out var center));
                    Assert.True(simulation.RayCast(origin + new Vector3(radius, 0, 0), down, 10, out var right));
                    Assert.True(simulation.RayCast(origin - new Vector3(radius, 0, 0), down, 10, out var left));
                    Assert.True(simulation.RayCast(origin + new Vector3(0, 0, radius), down, 10, out var front));
                    Assert.True(simulation.RayCast(origin - new Vector3(0, 0, radius), down, 10, out var back));
                    var normal = Vector3.Normalize(new Vector3(left.Point.Y - right.Point.Y, 2 * radius, back.Point.Y - front.Point.Y));
                    float clearance = Vector3.Dot(position - center.Point, normal);

                    legs.TargetVelocity = new Vector3(2, 0, 0.74f);
                    legs.Support = new LegsSupport(terrain, center.Point, normal, Height - clearance);
                    simulation.Update(simulation.FixedTimeStep);

                    if (i >= 60)
                    {
                        maxClearanceError = MathF.Max(maxClearanceError, MathF.Abs(clearance - (Height - Sag * normal.Y)));
                        maxNormalStep = MathF.Max(maxNormalStep, MathF.Acos(MathF.Min(1f, Vector3.Dot(normal, previousNormal))));
                    }
                    previousNormal = normal;
                }

                // The walk crosses the edges and the diagonals of eight cells
                Assert.True(legs.Position.X - start.X > 7f);
                Assert.True(maxClearanceError < 0.03f, $"The clearance left its height by {maxClearanceError}");
                Assert.True(maxNormalStep < 2f * MathF.PI / 180f, $"The normal of the support jumped by {maxNormalStep} rad");
            });
        }

        [Theory]
        [InlineData(LegsSupportKind.Stand, float.MaxValue)]
        [InlineData(LegsSupportKind.PushOnly, float.MaxValue)]
        [InlineData(LegsSupportKind.Stand, 0.5f)]
        public static void BumpDoesNotLaunch(LegsSupportKind kind, float maximumRiseSpeed)
        {
            Run(game =>
            {
                const float bump = 0.15f;

                var ground = AddGround(game);
                var legs = AddBodyOnLegs(game, new Vector3(0, Height - Sag, 0));
                legs.MaximumRiseSpeed = maximumRiseSpeed;
                var simulation = legs.Simulation!;

                float maxHeight = 0, maxSpeed = 0;
                for (int i = 0; i < 180; i++)
                {
                    // The ground under the legs is higher for a tenth of a second
                    float groundHeight = i is >= 60 and < 66 ? bump : 0f;
                    var position = legs.Position;
                    legs.Support = new LegsSupport(ground, new Vector3(position.X, groundHeight, position.Z), Vector3.UnitY, Height - (position.Y - groundHeight), kind);
                    simulation.Update(simulation.FixedTimeStep);

                    maxHeight = MathF.Max(maxHeight, legs.Position.Y);
                    maxSpeed = MathF.Max(maxSpeed, legs.LinearVelocity.Y);

                    // Three steps after the bump, the pull has taken back the speed the bump gave
                    if (i == 68 && kind == LegsSupportKind.Stand)
                        Assert.True(legs.LinearVelocity.Y <= 0f, $"The bump left the body a speed of {legs.LinearVelocity.Y}");
                }

                // The spring asks for the speed that removes the error and no more: the body never rises past the height the bump asked for
                float angularFrequency = legs.LegsFrequency * MathF.Tau;
                Assert.True(maxSpeed <= MathF.Min(maximumRiseSpeed, (bump + Sag) * angularFrequency / (2 * legs.LegsDampingRatio)) + 0.001f, $"The bump gave the body a speed of {maxSpeed}");
                Assert.True(maxHeight < Height - Sag + bump, $"The bump raised the body to {maxHeight}");
                Assert.Equal(Height - Sag, legs.Position.Y, 0.001f);
                Assert.Equal(0f, legs.LinearVelocity.Y, 0.001f);
            });
        }

        [Fact]
        public static void BodySupportTakesReaction()
        {
            Run(game =>
            {
                const float platformMass = Mass * 10;

                // A platform that only the legs push on
                var platform = new BodyComponent { Collider = new CompoundCollider { Colliders = { new BoxCollider { Size = new Vector3(4, 1, 4), Mass = platformMass } } }, Gravity = false };
                var platformEntity = new Entity { platform };
                platformEntity.Transform.Position = new Vector3(0, -0.5f, 0);
                game.SceneSystem.SceneInstance.RootScene.Entities.Add(platformEntity);

                var legs = AddBodyOnLegs(game, new Vector3(0, Height, 0));
                var simulation = legs.Simulation!;
                simulation.UsePerBodyAttributes = true;

                const int steps = 120;
                for (int i = 0; i < steps; i++)
                {
                    StandOnPlatform();
                    simulation.Update(simulation.FixedTimeStep);
                }

                float time = steps * (float)simulation.FixedTimeStep.TotalSeconds;
                float sharedForce = Weight * platformMass / (Mass + platformMass);

                // The body rides the platform, which takes the opposite of the force that carries the body
                Assert.Equal(platform.LinearVelocity.Y, legs.LinearVelocity.Y, 0.001f);
                Assert.Equal(-Weight * time, Mass * legs.LinearVelocity.Y + platformMass * platform.LinearVelocity.Y, Weight * time * 0.001f);
                Assert.Equal(sharedForce, legs.SupportForce.Y, sharedForce * 0.005f);

                // A jump pushes the platform away
                var bodyVelocity = legs.LinearVelocity;
                var platformVelocity = platform.LinearVelocity;
                StandOnPlatform();
                legs.Jump(new Vector3(0, 4, 0));
                Assert.Equal(bodyVelocity.Y + 4f, legs.LinearVelocity.Y, 0.0001f);
                Assert.Equal(platformVelocity.Y - 4f * Mass / platformMass, platform.LinearVelocity.Y, 0.0001f);

                void StandOnPlatform()
                {
                    var position = legs.Position;
                    float top = platform.Position.Y + 0.5f;
                    legs.Support = new LegsSupport(platform, new Vector3(position.X, top, position.Z), Vector3.UnitY, Height - (position.Y - top));
                }
            });
        }

        [Fact]
        public static void TractionStaysUnderItsLimit()
        {
            Run(game =>
            {
                var ground = AddGround(game);
                var legs = AddBodyOnLegs(game, new Vector3(0, Height - Sag, 0));
                legs.MaximumTractionForce = Weight * 0.5f;
                legs.TargetVelocity = new Vector3(3, 0, 4);
                var simulation = legs.Simulation!;

                const int steps = 30;
                for (int i = 0; i < steps; i++)
                {
                    StandOnGround(legs, ground);
                    simulation.Update(simulation.FixedTimeStep);

                    var force = legs.SupportForce;
                    Assert.True(new Vector2(force.X, force.Z).Length() <= legs.MaximumTractionForce * 1.0001f);
                }

                // The whole limit goes into the acceleration toward the target
                float time = steps * (float)simulation.FixedTimeStep.TotalSeconds;
                var velocity = legs.LinearVelocity;
                Assert.Equal(legs.MaximumTractionForce / Mass * time, new Vector2(velocity.X, velocity.Z).Length(), 0.01f);
                Assert.Equal(velocity.X * 4f, velocity.Z * 3f, 0.01f);

                for (int i = 0; i < 120; i++)
                {
                    StandOnGround(legs, ground);
                    simulation.Update(simulation.FixedTimeStep);
                }

                Assert.Equal(3f, legs.LinearVelocity.X, 0.01f);
                Assert.Equal(4f, legs.LinearVelocity.Z, 0.01f);
            });
        }

        [Fact]
        public static void HoldOnSteepSlope()
        {
            Run(game =>
            {
                // High over the ground: nothing carries the body along the normal of the slope
                var ground = AddGround(game);
                var legs = AddBodyOnLegs(game, new Vector3(0, 5, 0));
                var simulation = legs.Simulation!;

                // A slope too steep to stand on: the legs have half of the force that would hold the body in place
                var normal = Vector3.Normalize(new Vector3(1, 1, 0));
                var downhill = Vector3.Normalize(new Vector3(1, -1, 0));
                float slide = Weight * Vector3.Dot(new Vector3(0, -1, 0), downhill);
                legs.MaximumHoldForce = slide * 0.5f;

                const int steps = 30;
                for (int i = 0; i < steps; i++)
                {
                    legs.Support = new LegsSupport(ground, legs.Position - normal * Height, normal, 0f, LegsSupportKind.Hold);
                    simulation.Update(simulation.FixedTimeStep);

                    Assert.Equal(-legs.MaximumHoldForce, Vector3.Dot(legs.SupportForce, downhill), legs.MaximumHoldForce * 0.001f);
                    Assert.Equal(0f, Vector3.Dot(legs.SupportForce, normal), 0.01f);
                }

                float time = steps * (float)simulation.FixedTimeStep.TotalSeconds;
                Assert.Equal(slide * 0.5f / Mass * time, Vector3.Dot(legs.LinearVelocity, downhill), 0.01f);
            });
        }

        [Theory]
        [InlineData(1f, false)]
        [InlineData(float.MaxValue, true)]
        public static void WalkOnLightBody(float maximumSupportMassRatio, bool thrown)
        {
            Run(game =>
            {
                AddGround(game);

                // A box of a tenth of the mass of the body, lying on the ground
                var box = new BodyComponent { Collider = new CompoundCollider { Colliders = { new BoxCollider { Size = new Vector3(2, 0.5f, 2), Mass = Mass / 10 } } } };
                var boxEntity = new Entity { box };
                boxEntity.Transform.Position = new Vector3(0, 0.25f, 0);
                game.SceneSystem.SceneInstance.RootScene.Entities.Add(boxEntity);

                var legs = AddBodyOnLegs(game, new Vector3(0, 0.5f + Height - Sag, 0));
                legs.MaximumSupportMassRatio = maximumSupportMassRatio;
                var simulation = legs.Simulation!;

                float maxBoxSpeed = 0;
                for (int i = 0; i < 75; i++)
                {
                    // The box settles under the weight of the body, then the body walks
                    legs.TargetVelocity = i < 60 ? Vector3.Zero : new Vector3(3, 0, 0);
                    var position = legs.Position;
                    float top = box.Position.Y + 0.25f;
                    legs.Support = new LegsSupport(box, new Vector3(position.X, top, position.Z), Vector3.UnitY, Height - (position.Y - top));
                    simulation.Update(simulation.FixedTimeStep);

                    if (i >= 60)
                        maxBoxSpeed = MathF.Max(maxBoxSpeed, box.LinearVelocity.Length());
                }

                Assert.Equal(3f, legs.LinearVelocity.X - box.LinearVelocity.X, 0.05f);
                if (thrown)
                    Assert.True(maxBoxSpeed > 1f, $"The box moved at {maxBoxSpeed}");
                else
                    Assert.True(maxBoxSpeed < 0.05f, $"The box moved at {maxBoxSpeed}");
            });
        }

        [Fact]
        public static void TargetVelocityKeepsAwake()
        {
            Run(game =>
            {
                var ground = AddGround(game);
                var legs = AddBodyOnLegs(game, new Vector3(0, Height - Sag, 0));
                var simulation = legs.Simulation!;

                // A body at rest falls asleep, and the same support given again leaves it asleep
                int steps = 0;
                while (legs.Awake)
                {
                    Assert.True(steps++ < 600, "The body at rest did not fall asleep");
                    Step();
                }
                for (int i = 0; i < 30; i++)
                    Step();
                Assert.False(legs.Awake);

                // A target velocity wakes it up, and keeps it awake while the body hardly moves
                legs.TargetVelocity = new Vector3(0.001f, 0, 0);
                for (int i = 0; i < 300; i++)
                {
                    Step();
                    Assert.True(legs.Awake);
                }
                Assert.True(legs.Position.X > 0.004f);

                legs.TargetVelocity = Vector3.Zero;
                steps = 0;
                while (legs.Awake)
                {
                    Assert.True(steps++ < 600, "The body at rest did not fall asleep again");
                    Step();
                }

                // A support that changed wakes it up
                float height = legs.Position.Y;
                legs.Support = legs.Support!.Value with { HeightError = 0.1f };
                simulation.Update(simulation.FixedTimeStep);
                Assert.True(legs.Awake);
                Assert.True(legs.Position.Y > height);

                void Step()
                {
                    StandOnGround(legs, ground);
                    simulation.Update(simulation.FixedTimeStep);
                }
            });
        }

        [Fact]
        public static void SupportChanges()
        {
            Run(game =>
            {
                var ground = AddGround(game);
                var legs = AddBodyOnLegs(game, new Vector3(0, Height - Sag, 0));
                var simulation = legs.Simulation!;

                var stone = new BodyComponent { Collider = new CompoundCollider { Colliders = { new BoxCollider { Size = new Vector3(2, 0.5f, 2), Mass = Mass * 10 } } } };
                var stoneEntity = new Entity { stone };
                stoneEntity.Transform.Position = new Vector3(0, -2, 0);

                // From the static to a moving body and back, every few steps: the legs stop on the one and follow the other
                game.SceneSystem.SceneInstance.RootScene.Entities.Add(stoneEntity);
                stone.Kinematic = true;
                stone.LinearVelocity = new Vector3(0.5f, 0, 0);
                for (int i = 0; i < 60; i++)
                {
                    bool onStone = i / 5 % 2 == 1;
                    if (onStone)
                        StandOn(stone);
                    else
                        StandOnGround(legs, ground);
                    simulation.Update(simulation.FixedTimeStep);
                    AssertStands();
                    if (i % 5 == 4)
                        Assert.Equal(onStone ? 0.5f : 0f, legs.LinearVelocity.X, 0.01f);
                }
                stone.LinearVelocity = default;

                // The body under the legs leaves the simulation, with the constraint that held on to it
                StandOn(stone);
                simulation.Update(simulation.FixedTimeStep);
                stoneEntity.Scene = null;
                simulation.Update(simulation.FixedTimeStep);
                Assert.Equal(Vector3.Zero, legs.SupportForce);
                StandOnGround(legs, ground);
                simulation.Update(simulation.FixedTimeStep);
                Assert.True(legs.SupportForce.Y > 0);

                // A kinematic body takes no force, and stands again once it has its mass back
                legs.Kinematic = true;
                StandOnGround(legs, ground);
                simulation.Update(simulation.FixedTimeStep);
                Assert.Equal(Vector3.Zero, legs.SupportForce);
                legs.Kinematic = false;
                for (int i = 0; i < 60; i++)
                {
                    StandOnGround(legs, ground);
                    simulation.Update(simulation.FixedTimeStep);
                }
                AssertStands();

                // The body on legs leaves the simulation and returns
                var entity = legs.Entity;
                entity.Remove(legs);
                entity.Add(legs);
                for (int i = 0; i < 60; i++)
                {
                    StandOnGround(legs, ground);
                    simulation.Update(simulation.FixedTimeStep);
                }
                AssertStands();

                void StandOn(BodyComponent body)
                {
                    var position = legs.Position;
                    legs.Support = new LegsSupport(body, new Vector3(position.X, 0, position.Z), Vector3.UnitY, Height - position.Y);
                }

                void AssertStands()
                {
                    Assert.Equal(Height - Sag, legs.Position.Y, 0.002f);
                    Assert.Equal(Weight, legs.SupportForce.Y, Weight * 0.02f);
                }
            });
        }

        private static void Run(Action<GameTest> test)
        {
            var game = new GameTest();
            game.Script.AddTask(async () =>
            {
                game.ScreenShotAutomationEnabled = false;
                test(game);
                game.Exit();
            });
            RunGameTest(game);
        }

        /// <summary> A static whose top is the plane at height zero </summary>
        private static StaticComponent AddGround(GameTest game)
        {
            var ground = new StaticComponent { Collider = new CompoundCollider { Colliders = { new BoxCollider { Size = new Vector3(100, 1, 100) } } } };
            var entity = new Entity { ground };
            entity.Transform.Position = new Vector3(0, -0.5f, 0);
            game.SceneSystem.SceneInstance.RootScene.Entities.Add(entity);
            return ground;
        }

        private static BodyOnLegsComponent AddBodyOnLegs(GameTest game, Vector3 position)
        {
            var legs = new BodyOnLegsComponent
            {
                Collider = new CompoundCollider { Colliders = { new SphereCollider { Radius = 0.3f, Mass = Mass } } },
                LegsFrequency = 3f,
                LegsDampingRatio = 1f,
                MaximumPushForce = Weight * 4,
                MaximumPullForce = Weight * 4,
                MaximumTractionForce = Weight * 3,
            };
            var entity = new Entity { legs };
            entity.Transform.Position = position;
            game.SceneSystem.SceneInstance.RootScene.Entities.Add(entity);
            legs.Simulation!.PoseLinearDamping = 0f;
            return legs;
        }

        /// <summary> Gives <paramref name="legs"/> the plane at height zero as a game would probe it </summary>
        private static void StandOnGround(BodyOnLegsComponent legs, StaticComponent ground)
        {
            var position = legs.Position;
            legs.Support = new LegsSupport(ground, new Vector3(position.X, 0, position.Z), Vector3.UnitY, Height - position.Y);
        }

        private class Hills : IHeightfieldSampler
        {
            public static float HeightAt(float x, float z) => 1.5f * MathF.Sin(x * 0.35f) * MathF.Cos(z * 0.27f);

            public void FillSamples(Span<Sample> samples)
            {
                foreach (ref Sample sample in samples)
                    sample.Height = HeightAt(sample.SampleCoord.X, sample.SampleCoord.Y);
            }
        }
    }
}
