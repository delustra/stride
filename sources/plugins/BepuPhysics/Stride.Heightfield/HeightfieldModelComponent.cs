// Copyright (c) .NET Foundation and Contributors (https://dotnetfoundation.org/ & https://stride3d.net)
// Distributed under the MIT license. See the LICENSE.md file in the project root for more information.

using System.ComponentModel;
using Stride.Core;
using Stride.Core.Annotations;
using Stride.Core.Mathematics;
using Stride.Engine;
using Stride.Engine.Design;
using Stride.Rendering;
using Stride.Rendering.ProceduralModels;

namespace Stride.Heightfield;

/// <summary>
/// Basic rendering component for an <see cref="IHeightfieldSource"/> mesh.
/// Rendered as tiles of a plane that covers the heightfield, or as one plane around the camera (<see cref="VirtualPlaneRatio"/>).
/// Work in conjunction with a material hosting a <see cref="HeightfieldDisplacementFeature"/>.
/// </summary>
[DataContract("HeightfieldModelComponent")]
[Display("Heightfield Model Component", Expand = ExpandRule.Once)]
[ComponentCategory("Model")]
[DefaultEntityComponentProcessor(typeof(Processor))]
[DefaultEntityComponentRenderer(typeof(HeightfieldTileProcessor))]
public class HeightfieldModelComponent : EntityComponent
{
    private int _version = 1;

    /// <summary>
    /// The material to use for the mesh. Must have <see cref="HeightfieldDisplacementFeature"/> set as the displacement feature.
    /// </summary>
    public readonly MaterialInstance Material = new();

    /// <summary>
    /// The <see cref="Stride.Rendering.RenderGroup"/> to assign for this mesh
    /// </summary>
    [DefaultValue(RenderGroup.Group0)]
    public RenderGroup RenderGroup { get; set; }

    /// <summary>
    /// The heightfield that this component draws. Its coarse blocks give each tile the range of its own heights.
    /// </summary>
    /// <remarks>
    /// Without it, each tile takes the range of the whole heightfield, and a view culls fewer of them.
    /// A tile reads its range once: heights that change later do not move its bounds.
    /// </remarks>
    [DefaultValue(null)]
    public IHeightfieldPhysicsSource? HeightfieldSource { get; set; }

    /// <summary>
    /// A tile closer to the camera than this many times its size is replaced by four tiles with quads of half the size.
    /// </summary>
    /// <remarks>
    /// Used when the material tessellates and displaces in the domain stage: the tessellation hides the change of size.
    /// Otherwise all tiles have quads of the same size.
    /// The size of the quads doubles as many times as two divides <see cref="Tessellation"/> minus one: 257 or 513 give every size, 128 only one.
    /// The camera is the first one of the graphics compositor.
    /// </remarks>
    [DataMemberRange(minimum: 0)]
    [DefaultValue(1.5f)]
    public float TileSplitDistance { get; set; } = 1.5f;

    internal int Version => _version;

    /// <summary>
    /// Control whether the plane is stretched across the whole heightfield (0), or centered around the camera (>=1), best for very large terrain.
    /// A value greater than one stretches the mesh across a larger amount of heightfield subdivision,
    /// for example: two would have a ratio of two heightfield subdivisions per vertices
    /// </summary>
    public int VirtualPlaneRatio { get; set; } = 0;

    /// <summary>
    /// The amount of subdivisions for the plane, 4 producing a grid of 4^2 vertices
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">Value must be greater than one</exception>
    [DataMemberRange(minimum: 2)]
    public int Tessellation
    {
        get;
        set
        {
            ArgumentOutOfRangeException.ThrowIfLessThan(value, 2);
            field = value;
            _version++;
        }
    } = 128;

    public class AssociatedData
    {
        public ModelComponent ModelComponent = new();
        public int Version;
        public Model? Model;
    }

    public class Processor : EntityProcessor<HeightfieldModelComponent, AssociatedData>
    {
        protected override AssociatedData GenerateComponentData(Entity entity, HeightfieldModelComponent component)
        {
            return new AssociatedData();
        }

        protected override void OnEntityComponentAdding(Entity entity, HeightfieldModelComponent component, AssociatedData data)
        {
            base.OnEntityComponentAdding(entity, component, data);
            entity.Components.Add(data.ModelComponent);
        }

        protected override void OnEntityComponentRemoved(Entity entity, HeightfieldModelComponent component, AssociatedData data)
        {
            entity.Components.Remove(data.ModelComponent);
            base.OnEntityComponentRemoved(entity, component, data);

            Dispose(ref data.Model);
        }

        public override void Draw(RenderContext context)
        {
            base.Draw(context);

            foreach (var (heightfieldRendering, data) in ComponentDatas)
            {
                // HeightfieldTileProcessor draws a plane that covers the whole heightfield
                bool drawsPlane = heightfieldRendering.VirtualPlaneRatio > 0;
                if (!drawsPlane)
                {
                    Dispose(ref data.Model);
                    data.ModelComponent.Model = null;
                    data.Version = 0;
                }
                else if (data.Version != heightfieldRendering._version)
                {
                    data.Version = heightfieldRendering._version;
                    Generate(ref data.Model, data.ModelComponent, heightfieldRendering);
                }

                data.ModelComponent.RenderGroup = heightfieldRendering.RenderGroup;

                var mat = heightfieldRendering.Material.Material;
                if (mat is null)
                    continue;

                data.ModelComponent.Materials[0] = mat;

                if (mat.Passes.Count == 0)
                    continue; // Async compilation

                var parameterCollection = mat.Passes[0].Parameters;

                var fieldSubdivision = parameterCollection.Get(HeightfieldDisplacementPropertiesKeys.HeightfieldSubdivision);
                var fieldSize = parameterCollection.Get(HeightfieldDisplacementPropertiesKeys.HeightfieldSize);
                var fieldMinHeight = parameterCollection.Get(HeightfieldDisplacementPropertiesKeys.HeightfieldMinHeight);
                var fieldMaxHeight = parameterCollection.Get(HeightfieldDisplacementPropertiesKeys.HeightfieldMaxHeight);

                var fieldCellCount = fieldSubdivision - 1;
                var fieldCellSize = fieldSize / fieldCellCount * 2;

                var renderedCellCount = (heightfieldRendering.Tessellation - 1);
                var fieldSizeForRenderedCellSize = fieldCellSize * renderedCellCount;

                var planeSize = fieldSize;
                if (heightfieldRendering.VirtualPlaneRatio > 0)
                    planeSize = Math.Min(fieldSizeForRenderedCellSize * heightfieldRendering.VirtualPlaneRatio, planeSize);
                var cellSize = planeSize / renderedCellCount;
                parameterCollection.Set(HeightfieldDisplacementPropertiesKeys.PlaneCellSize, cellSize);
                parameterCollection.Set(HeightfieldDisplacementPropertiesKeys.PlaneSize, planeSize);

                if (data.Model == null)
                    continue;

                BoundingBox bb;
                bb.Minimum = default;
                bb.Maximum = new Vector3(fieldSize);
                bb.Minimum.Y = fieldMinHeight;
                bb.Maximum.Y = fieldMaxHeight;

                BoundingSphere bs;
                bs.Center = bb.Center;
                bs.Radius = bb.Extent.Length();

                data.Model.Meshes[0].BoundingBox = bb;
                data.Model.Meshes[0].BoundingSphere = bs;
            }
        }

        private void Generate(ref Model? model, ModelComponent modelComponent, HeightfieldModelComponent component)
        {
            Dispose(ref model);

            model = new PlaneProceduralModel
            {
                // Tessellation for plane is the amount of quads, while here it is the amount of vertices
                Tessellation = new Int2(component.Tessellation - 1),
                Size = Vector2.One,
                UvScale = Vector2.One,
                LocalOffset = new Vector3(0.5f, 0, 0.5f),
                NumberOfTextureCoordinates = 1
            }.Generate(Services);

            foreach (var m in model.Meshes)
            {
                m.Name = "HeightfieldMesh";
            }

            modelComponent.Model = model;
        }

        private void Dispose(ref Model? model)
        {
            var previous = Interlocked.Exchange(ref model, null);
            if (previous == null)
                return;

            foreach (var mesh in previous.Meshes)
            {
                mesh.Draw.IndexBuffer.Buffer.Dispose();
                foreach (var vBuffer in mesh.Draw.VertexBuffers)
                    vBuffer.Buffer.Dispose();
            }
        }
    }
}
