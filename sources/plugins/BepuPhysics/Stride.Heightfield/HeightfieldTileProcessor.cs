// Copyright (c) .NET Foundation and Contributors (https://dotnetfoundation.org/ & https://stride3d.net)
// Distributed under the MIT license. See the LICENSE.md file in the project root for more information.

using Stride.Core;
using Stride.Core.Mathematics;
using Stride.Engine;
using Stride.Graphics;
using Stride.Rendering;
using Stride.Rendering.Compositing;
using Stride.Rendering.Materials;
using Stride.Rendering.ProceduralModels;
using Buffer = Stride.Graphics.Buffer;

namespace Stride.Heightfield;

/// <summary>
/// Draws a <see cref="HeightfieldModelComponent"/> that covers its whole heightfield as tiles with bounds of their own,
/// so that each view culls them, and with larger quads far from the camera when the material tessellates.
/// </summary>
internal sealed class HeightfieldTileProcessor : EntityProcessor<HeightfieldModelComponent, HeightfieldTileProcessor.TileData>, IEntityComponentRenderProcessor
{
    private readonly List<HeightfieldTile> selection = [];
    private int frame;

    public VisibilityGroup VisibilityGroup { get; set; } = null!;

    internal sealed class TileSlot
    {
        public required Mesh Mesh;
        public required RenderMesh[] RenderMeshes;
        // One draw for each combination of sides that have a finer neighbor
        public readonly MeshDraw?[] Draws = new MeshDraw?[16];
        public bool Enabled;
        public int Frame;
        // The heights of the tile, read from the blocks of the source when the tile is first drawn
        public HeightRange? Range;
    }

    internal sealed class TileData
    {
        public int Version;
        public Model? Model;
        public HeightfieldTileTree? Tree;
        public Material? Material;
        public int PassCount;
        public bool IsShadowCaster;
        public bool HasTransparency;
        public bool LevelOfDetail;
        public IHeightfieldPhysicsSource? Source;
        public readonly Dictionary<int, TileSlot> Slots = [];
        public readonly List<TileSlot> Enabled = [];
        public readonly Dictionary<(int Stride, int QuadsX, int QuadsY, int FinerSides), IndexBufferBinding> IndexBuffers = [];
    }

    protected override TileData GenerateComponentData(Entity entity, HeightfieldModelComponent component)
    {
        return new TileData();
    }

    protected override void OnEntityComponentRemoved(Entity entity, HeightfieldModelComponent component, TileData data)
    {
        Release(data);
        base.OnEntityComponentRemoved(entity, component, data);
    }

    public override void Draw(RenderContext context)
    {
        base.Draw(context);
        frame++;

        foreach (var (component, data) in ComponentDatas)
        {
            var material = component.Material.Material;
            if (component.VirtualPlaneRatio > 0 || material is null || material.Passes.Count == 0)
            {
                Release(data);
                continue;
            }

            if (data.Version != component.Version || data.Model is null)
            {
                Release(data);
                data.Version = component.Version;
                data.Model = new PlaneProceduralModel
                {
                    Tessellation = new Int2(component.Tessellation - 1),
                    Size = Vector2.One,
                    UvScale = Vector2.One,
                    LocalOffset = new Vector3(0.5f, 0, 0.5f),
                    NumberOfTextureCoordinates = 1,
                }.Generate(Services);
                data.Tree = new HeightfieldTileTree(component.Tessellation - 1);
            }

            var firstPass = material.Passes[0];
            bool levelOfDetail = firstPass.TessellationMethod != StrideTessellationMethod.None;
            bool isShadowCaster = component.Material.IsShadowCaster;

            // A tile registers again when the render stages of its meshes change
            if (data.Material != material || data.PassCount != material.Passes.Count || data.IsShadowCaster != isShadowCaster
                || data.HasTransparency != firstPass.HasTransparency || data.LevelOfDetail != levelOfDetail)
            {
                RemoveSlots(data);
                data.Material = material;
                data.PassCount = material.Passes.Count;
                data.IsShadowCaster = isShadowCaster;
                data.HasTransparency = firstPass.HasTransparency;
                data.LevelOfDetail = levelOfDetail;
            }

            var parameters = firstPass.Parameters;
            float fieldSize = parameters.Get(HeightfieldDisplacementPropertiesKeys.HeightfieldSize);
            var fieldRange = new HeightRange(
                parameters.Get(HeightfieldDisplacementPropertiesKeys.HeightfieldMinHeight),
                parameters.Get(HeightfieldDisplacementPropertiesKeys.HeightfieldMaxHeight));

            int cells = component.Tessellation - 1;
            float cellSize = fieldSize / cells;
            var world = component.Entity.Transform.WorldMatrix;

            if (levelOfDetail && TryGetEye(world, out var eye))
            {
                float eyeHeight = Math.Max(Math.Max(fieldRange.MinHeight - eye.Y, eye.Y - fieldRange.MaxHeight), 0);
                data.Tree!.Select(eye.X / cellSize, eye.Z / cellSize, eyeHeight / cellSize, component.TileSplitDistance, selection);
            }
            else
            {
                data.Tree!.SelectUniform(selection);
            }

            if (data.Source != component.HeightfieldSource)
            {
                data.Source = component.HeightfieldSource;
                foreach (var slot in data.Slots.Values)
                    slot.Range = null;
            }

            CoarseBlocks? blocks = null;
            var modelComponent = component.Entity.Get<ModelComponent>();

            foreach (var tile in selection)
            {
                if (!data.Slots.TryGetValue(tile.Index, out var slot))
                {
                    slot = CreateSlot(data, material, (object?)modelComponent ?? component);
                    data.Slots.Add(tile.Index, slot);
                }

                slot.Mesh.Draw = slot.Draws[tile.FinerSides] ??= CreateDraw(data, component.Tessellation, tile);

                int endX = tile.CellX + tile.QuadsX * tile.Stride;
                int endY = tile.CellY + tile.QuadsY * tile.Stride;
                var range = slot.Range ??= (blocks ??= new CoarseBlocks(data.Source))
                    .GetRange((float)tile.CellX / cells, (float)tile.CellY / cells, (float)endX / cells, (float)endY / cells, fieldRange);
                var bounds = new BoundingBoxExt(
                    new Vector3(tile.CellX * cellSize, range.MinHeight, tile.CellY * cellSize),
                    new Vector3(endX * cellSize, range.MaxHeight, endY * cellSize));
                bounds.Transform(world);

                for (int pass = 0; pass < slot.RenderMeshes.Length; pass++)
                {
                    var renderMesh = slot.RenderMeshes[pass];
                    renderMesh.Enabled = true;
                    renderMesh.RenderGroup = component.RenderGroup;
                    renderMesh.MaterialPass = material.Passes[pass];
                    renderMesh.World = world;
                    renderMesh.BoundingBox = bounds;
                }

                if (!slot.Enabled)
                {
                    slot.Enabled = true;
                    data.Enabled.Add(slot);
                }
                slot.Frame = frame;
            }

            // Disable the tiles of the previous frames that this one did not select
            for (int i = data.Enabled.Count - 1; i >= 0; i--)
            {
                var slot = data.Enabled[i];
                if (slot.Frame == frame)
                    continue;

                slot.Enabled = false;
                foreach (var renderMesh in slot.RenderMeshes)
                    renderMesh.Enabled = false;
                data.Enabled[i] = data.Enabled[^1];
                data.Enabled.RemoveAt(data.Enabled.Count - 1);
            }
        }
    }

    protected override void OnSystemRemove()
    {
        foreach (var (_, data) in ComponentDatas)
            Release(data);
        base.OnSystemRemove();
    }

    // The position of the first camera of the graphics compositor, in the space of the heightfield
    private bool TryGetEye(in Matrix world, out Vector3 eye)
    {
        eye = default;
        var cameras = Services.GetService<SceneSystem>()?.GraphicsCompositor?.Cameras;
        if (cameras is null)
            return false;

        foreach (var slot in cameras)
        {
            if (slot.Camera is not { Enabled: true } camera)
                continue;

            var inverseWorld = Matrix.Invert(world);
            var position = camera.Entity.Transform.WorldMatrix.TranslationVector;
            Vector3.TransformCoordinate(ref position, ref inverseWorld, out eye);
            return true;
        }
        return false;
    }

    private TileSlot CreateSlot(TileData data, Material material, object source)
    {
        var mesh = new Mesh { Name = "HeightfieldTile" };
        var renderMeshes = new RenderMesh[material.Passes.Count];
        for (int pass = 0; pass < renderMeshes.Length; pass++)
        {
            renderMeshes[pass] = new RenderMesh
            {
                Source = source,
                Mesh = mesh,
                MaterialPass = material.Passes[pass],
                IsShadowCaster = data.IsShadowCaster,
                Enabled = false,
            };
        }

        lock (VisibilityGroup.RenderObjects)
        {
            foreach (var renderMesh in renderMeshes)
                VisibilityGroup.RenderObjects.Add(renderMesh);
        }
        return new TileSlot { Mesh = mesh, RenderMeshes = renderMeshes };
    }

    private MeshDraw CreateDraw(TileData data, int lineWidth, in HeightfieldTile tile)
    {
        var key = (tile.Stride, tile.QuadsX, tile.QuadsY, tile.FinerSides);
        if (!data.IndexBuffers.TryGetValue(key, out var indexBuffer))
        {
            var indices = HeightfieldTileTree.BuildIndices(lineWidth, tile);
            var graphicsDevice = Services.GetSafeServiceAs<IGraphicsDeviceService>().GraphicsDevice;
            indexBuffer = new IndexBufferBinding(Buffer.Index.New(graphicsDevice, indices), true, indices.Length);
            data.IndexBuffers.Add(key, indexBuffer);
        }

        // The tile reads the vertices of the plane from its own first vertex on
        var vertices = data.Model!.Meshes[0].Draw.VertexBuffers[0];
        int firstVertex = tile.CellY * lineWidth + tile.CellX;
        return new MeshDraw
        {
            PrimitiveType = PrimitiveType.TriangleList,
            DrawCount = indexBuffer.Count,
            IndexBuffer = indexBuffer,
            VertexBuffers = [new VertexBufferBinding(vertices.Buffer, vertices.Declaration, vertices.Count - firstVertex, vertices.Stride, vertices.Offset + firstVertex * vertices.Stride)],
        };
    }

    private void RemoveSlots(TileData data)
    {
        if (data.Slots.Count > 0)
        {
            lock (VisibilityGroup.RenderObjects)
            {
                foreach (var slot in data.Slots.Values)
                {
                    foreach (var renderMesh in slot.RenderMeshes)
                        VisibilityGroup.RenderObjects.Remove(renderMesh);
                }
            }
        }
        data.Slots.Clear();
        data.Enabled.Clear();
        data.Material = null;
    }

    private void Release(TileData data)
    {
        RemoveSlots(data);

        foreach (var indexBuffer in data.IndexBuffers.Values)
            indexBuffer.Buffer.Dispose();
        data.IndexBuffers.Clear();

        if (data.Model is not null)
        {
            foreach (var mesh in data.Model.Meshes)
            {
                mesh.Draw.IndexBuffer.Buffer.Dispose();
                foreach (var vertexBuffer in mesh.Draw.VertexBuffers)
                    vertexBuffer.Buffer.Dispose();
            }
            data.Model = null;
        }
        data.Tree = null;
    }

    /// <summary>
    /// The height ranges of the blocks of a heightfield.
    /// </summary>
    private readonly struct CoarseBlocks
    {
        private readonly HeightRange[]? blocks;
        private readonly int subdivision;
        private readonly int interval;
        private readonly int samples;

        public CoarseBlocks(IHeightfieldPhysicsSource? source)
        {
            if (source is null)
                return;

            source.GetColliderData(out _, out blocks, out subdivision, out interval);
            samples = source.Subdivision;
        }

        /// <summary>
        /// Returns the range of the heights over a part of the heightfield, given as fractions of its size.
        /// </summary>
        public HeightRange GetRange(float minX, float minY, float maxX, float maxY, HeightRange fallback)
        {
            if (blocks is null || blocks.Length < subdivision * subdivision || interval < 1)
                return fallback;

            int lastBlock = subdivision - 1;
            int startX = Math.Clamp((int)(minX * (samples - 1)) / interval, 0, lastBlock);
            int startY = Math.Clamp((int)(minY * (samples - 1)) / interval, 0, lastBlock);
            int endX = Math.Clamp((int)MathF.Ceiling(maxX * (samples - 1)) / interval, 0, lastBlock);
            int endY = Math.Clamp((int)MathF.Ceiling(maxY * (samples - 1)) / interval, 0, lastBlock);

            var range = new HeightRange(float.PositiveInfinity, float.NegativeInfinity);
            for (int y = startY; y <= endY; y++)
            {
                for (int x = startX; x <= endX; x++)
                {
                    var block = blocks[y * subdivision + x];
                    range.MinHeight = Math.Min(range.MinHeight, block.MinHeight);
                    range.MaxHeight = Math.Max(range.MaxHeight, block.MaxHeight);
                }
            }
            return range;
        }
    }
}
