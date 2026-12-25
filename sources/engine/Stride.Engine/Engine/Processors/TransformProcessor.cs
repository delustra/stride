// Copyright (c) .NET Foundation and Contributors (https://dotnetfoundation.org/ & https://stride3d.net) and Silicon Studio Corp. (https://www.siliconstudio.co.jp)
// Distributed under the MIT license. See the LICENSE.md file in the project root for more information.

using System;
using System.Collections.Generic;
using System.Linq;
using System.Numerics;
using Stride.Core.Collections;
using Stride.Core.Threading;
using Stride.Rendering;

namespace Stride.Engine.Processors
{
    /// <summary>
    /// Handle <see cref="TransformComponent.Children"/> and updates <see cref="TransformComponent.WorldMatrix"/> of entities.
    /// </summary>
    public class TransformProcessor : EntityProcessor<TransformComponent>
    {
        /// <summary>
        /// List of root entities <see cref="TransformComponent"/> of every <see cref="Entity"/> in <see cref="EntityManager"/>.
        /// </summary>
        internal readonly HashSet<TransformComponent> TransformationRoots = new HashSet<TransformComponent>();

        /// <summary>
        /// The list of the components that are not special roots.
        /// </summary>
        /// <remarks>This field is instantiated here to avoid reallocation at each frames</remarks>
        private readonly FastCollection<TransformComponent> notSpecialRootComponents = new FastCollection<TransformComponent>();
        private readonly FastCollection<TransformComponent> modelNodeLinkComponents = new FastCollection<TransformComponent>();

        private readonly List<TransformComponent> moved = new();

        /// <summary>
        /// Raised at the end of each update of the world matrices with the transforms whose <see cref="TransformComponent.WorldMatrix"/> changed since the last update.
        /// </summary>
        /// <remarks>
        /// A transform that entered the scene counts as moved in its first update.
        /// A transform can be listed twice when a model node link updates it again.
        /// The list is valid only during the call.
        /// The processor compares the world matrices only while something listens, so a game that does not listen pays nothing.
        /// </remarks>
        public event Action<IReadOnlyList<TransformComponent>> Moved;

        private ModelNodeLinkProcessor modelNodeLinkProcessor;
        private ModelNodeLinkProcessor ModelNodeLinkProcessor
        {
            get
            {
                if (modelNodeLinkProcessor == null)
                    modelNodeLinkProcessor = EntityManager.Processors.OfType<ModelNodeLinkProcessor>().FirstOrDefault();

                return modelNodeLinkProcessor;
            }
        }

        /// <summary>
        /// Initializes a new instance of the <see cref="TransformProcessor" /> class.
        /// </summary>
        public TransformProcessor()
        {
            Order = -200;
        }

        /// <inheritdoc/>
        protected internal override void OnSystemAdd()
        {
        }

        /// <inheritdoc/>
        protected internal override void OnSystemRemove()
        {
            TransformationRoots.Clear();
        }

        /// <inheritdoc/>
        protected override void OnEntityComponentAdding(Entity entity, TransformComponent component, TransformComponent data)
        {
            // A transform that comes back where it stood counts as moved too
            component.ReportedWorldMatrix = default;

            if (component.Parent == null)
            {
                TransformationRoots.Add(component);
            }

            foreach (var child in data.Children)
            {
                InternalAddEntity(child.Entity);
            }
        }

        /// <inheritdoc/>
        protected override void OnEntityComponentRemoved(Entity entity, TransformComponent component, TransformComponent data)
        {
            var entityToRemove = new List<Entity>();
            foreach (var child in data.Children)
            {
                entityToRemove.Add(child.Entity);
            }

            foreach (var childEntity in entityToRemove)
            {
                InternalRemoveEntity(childEntity, false);
            }

            if (component.Parent == null)
            {
                TransformationRoots.Remove(component);
            }
        }

        internal unsafe void UpdateTransformations(FastCollection<TransformComponent> transformationComponents)
        {
            if (Moved is not null)
            {
                UpdateReportingMoves(transformationComponents);
                return;
            }

            Dispatcher.ForBatched(transformationComponents.Count, transformationComponents, &UpdateTransformationsRecursive);

            // Re-update model node links to avoid one frame delay compared reference model (ideally entity should be sorted to avoid this in future).
            if (ModelNodeLinkProcessor != null)
            {
                modelNodeLinkComponents.Clear();
                foreach (var modelNodeLink in ModelNodeLinkProcessor.ModelNodeLinkComponents)
                {
                    modelNodeLinkComponents.Add(modelNodeLink.Entity.Transform);
                }
                Dispatcher.ForBatched(modelNodeLinkComponents.Count, modelNodeLinkComponents, &UpdateTransformationsRecursive);
            }
        }

        private void UpdateReportingMoves(FastCollection<TransformComponent> transformationComponents)
        {
            Dispatcher.ForBatched(transformationComponents.Count, new ReportingJob { Processor = this, Transforms = transformationComponents });

            if (ModelNodeLinkProcessor != null)
            {
                modelNodeLinkComponents.Clear();
                foreach (var modelNodeLink in ModelNodeLinkProcessor.ModelNodeLinkComponents)
                {
                    modelNodeLinkComponents.Add(modelNodeLink.Entity.Transform);
                }
                Dispatcher.ForBatched(modelNodeLinkComponents.Count, new ReportingJob { Processor = this, Transforms = modelNodeLinkComponents });
            }
        }

        private readonly struct ReportingJob : Dispatcher.IBatchJob
        {
            public required TransformProcessor Processor { get; init; }
            public required FastCollection<TransformComponent> Transforms { get; init; }

            public void Process(int start, int endExclusive)
            {
                var found = foundOnThisThread ??= new List<TransformComponent>();
                UpdateReportingRecursive(Transforms, start, endExclusive, found);
                if (found.Count == 0)
                    return;

                lock (Processor.moved)
                    Processor.moved.AddRange(found);
                found.Clear();
            }
        }

        /// <summary> The moved transforms one batch found, kept per thread so a frame allocates nothing. </summary>
        [ThreadStatic] private static List<TransformComponent> foundOnThisThread;

        private static void UpdateReportingRecursive(FastCollection<TransformComponent> transforms, int from, int toExclusive, List<TransformComponent> found)
        {
            for (int i = from; i < toExclusive; i++)
            {
                var transform = transforms[i];
                transform.UpdateLocalMatrix();
                transform.UpdateWorldMatrixInternal(false);
                if (SameBits(transform.WorldMatrix, transform.ReportedWorldMatrix) == false)
                {
                    transform.ReportedWorldMatrix = transform.WorldMatrix;
                    found.Add(transform);
                }
                UpdateReportingRecursive(transform.Children, 0, transform.Children.Count, found);
            }
        }

        /// <summary> Whether two matrices are equal bit for bit, so the smallest move counts. </summary>
        private static bool SameBits(in Matrix4x4 a, in Matrix4x4 b)
            => System.Runtime.InteropServices.MemoryMarshal.AsBytes(new ReadOnlySpan<Matrix4x4>(in a)).SequenceEqual(System.Runtime.InteropServices.MemoryMarshal.AsBytes(new ReadOnlySpan<Matrix4x4>(in b)));

        private static void UpdateTransformationsRecursive(FastCollection<TransformComponent> transforms, int from, int toExclusive)
        {
            for (int i = from; i < toExclusive; i++)
            {
                var transform = transforms[i];
                transform.UpdateLocalMatrix();
                transform.UpdateWorldMatrixInternal(false);
                UpdateTransformationsRecursive(transform.Children, 0, transform.Children.Count);
            }
        }

        /// <summary>
        /// Updates all the <see cref="TransformComponent.WorldMatrix"/>.
        /// </summary>
        /// <param name="context">The render context.</param>
        public override void Draw(RenderContext context)
        {
            notSpecialRootComponents.Clear();
            foreach (var t in TransformationRoots)
                notSpecialRootComponents.Add(t);

            // Update scene transforms
            // TODO: Entity processors should not be aware of scenes
            var sceneInstance = EntityManager as SceneInstance;
            if (sceneInstance?.RootScene != null)
            {
                UpdateTransformationsRecursive(sceneInstance.RootScene);
            }

            // Special roots are already filtered out
            UpdateTransformations(notSpecialRootComponents);

            if (Moved is { } listeners)
            {
                try
                {
                    listeners(moved);
                }
                finally
                {
                    moved.Clear();
                }
            }
        }

        private static void UpdateTransformationsRecursive(Scene scene)
        {
            scene.UpdateWorldMatrixInternal(false);

            foreach (var childScene in scene.Children)
            {
                UpdateTransformationsRecursive(childScene);
            }
        }
        
        internal void NotifyChildrenCollectionChanged(TransformComponent transformComponent, bool added)
        {
            // Ignore if transform component is being moved inside the same root scene (no need to add/remove)
            if (transformComponent.IsMovingInsideRootScene)
            {
                // Still need to update transformation roots
                if (transformComponent.Parent == null)
                {
                    if(added)
                    {
                        TransformationRoots.Add(transformComponent);
                    }
                    else
                    {
                        TransformationRoots.Remove(transformComponent);
                    }
                }
            }
            // Added/removed children of entities in the entity manager have to be added/removed of the entity manager.
            else
            {
                if (added)
                {
                    InternalAddEntity(transformComponent.Entity);
                }
                else
                {
                    InternalRemoveEntity(transformComponent.Entity, false);
                }
            }
        }
    }
}
