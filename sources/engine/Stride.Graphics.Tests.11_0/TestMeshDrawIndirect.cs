// Copyright (c) .NET Foundation and Contributors (https://dotnetfoundation.org/ & https://stride3d.net)
// Distributed under the MIT license. See the LICENSE.md file in the project root for more information.

using System.Runtime.CompilerServices;
using System.Threading.Tasks;

using Xunit;

using Stride.Core;
using Stride.Core.Mathematics;
using Stride.Engine;
using Stride.Graphics.Regression;
using Stride.Rendering;
using Stride.Rendering.Colors;
using Stride.Rendering.Compositing;
using Stride.Rendering.ComputeEffect;
using Stride.Rendering.Lights;
using Stride.Rendering.Materials;
using Stride.Rendering.Materials.ComputeColors;
using System.Numerics;

namespace Stride.Graphics.Tests;

/// <summary>
///   Draws a mesh through <see cref="MeshRenderFeature"/>, directly or with <see cref="MeshDraw.IndirectArguments"/> that a
///   compute shader writes in each frame before the scene is drawn.
/// </summary>
/// <remarks>
///   The mesh has a degenerate triangle (vertices 0 to 2) and a triangle that covers the view (vertices 3 to 5). Its
///   <see cref="MeshDraw.StartLocation"/> picks one of them, and the indirect arguments start at the second.
/// </remarks>
public class TestMeshDrawIndirect : GameTestBase
{
    private const int Size = 32;

    private static readonly Vector3[] Positions =
    [
        Vector3.Zero, Vector3.Zero, Vector3.Zero,
        new(-10, -10, 0), new(-10, 30, 0), new(30, -10, 0),
    ];

    private readonly bool indexed;
    private readonly int startLocation;
    private readonly bool indirect;

    private Texture view;
    private Buffer arguments;
    private Buffer argumentsSource;
    private ComputeEffectShader argumentsWriter;

    public TestMeshDrawIndirect() : this(indexed: true, startLocation: 0, indirect: false)
    {
    }

    private TestMeshDrawIndirect(bool indexed, int startLocation, bool indirect)
    {
        this.indexed = indexed;
        this.startLocation = startLocation;
        this.indirect = indirect;
        GraphicsDeviceManager.PreferredBackBufferWidth = Size;
        GraphicsDeviceManager.PreferredBackBufferHeight = Size;
        GraphicsDeviceManager.PreferredDepthStencilFormat = PixelFormat.D24_UNorm_S8_UInt;
        GraphicsDeviceManager.PreferredGraphicsProfile = [GraphicsProfile.Level_11_0];
    }

    [SkippableTheory]
    [InlineData(true)]
    [InlineData(false)]
    public void MeshWithoutArgumentsDrawsDrawCount(bool indexed)
    {
        Assert.True(IsCovered(Render(indexed, startLocation: 3, indirect: false)));
        Assert.False(IsCovered(Render(indexed, startLocation: 0, indirect: false)));
    }

    [SkippableTheory]
    [InlineData(true)]
    [InlineData(false)]
    public void MeshDrawsGpuWrittenArguments(bool indexed)
    {
        // The draw count and start location of the mesh pick the degenerate triangle, the arguments the other one
        Assert.True(IsCovered(Render(indexed, startLocation: 0, indirect: true)));
    }

    protected override async Task LoadContent()
    {
        await base.LoadContent();

        view = Texture.New2D(GraphicsDevice, Size, Size, PixelFormat.R8G8B8A8_UNorm, TextureFlags.ShaderResource | TextureFlags.RenderTarget).DisposeBy(this);

        var camera = new CameraComponent();
        var compositor = GraphicsCompositorHelper.CreateDefault(enablePostEffects: false, camera: camera, clearColor: Color.Black, graphicsProfile: GraphicsProfile.Level_11_0);
        compositor.Game = new SceneRendererCollection
        {
            new DelegateSceneRenderer(WriteArguments),
            new RenderTextureSceneRenderer { RenderTexture = view, Child = compositor.Game },
        };

        var scene = new Scene();
        var cameraEntity = new Entity { camera };
        cameraEntity.Transform.Position = new Vector3(0, 0, 3);
        scene.Entities.Add(cameraEntity);
        scene.Entities.Add(new Entity { new LightComponent { Type = new LightAmbient { Color = new ColorRgbProvider(Color.White) } } });
        scene.Entities.Add(new Entity { new ModelComponent { Model = CreateModel() } });

        SceneSystem.SceneInstance = new SceneInstance(Services, scene);
        SceneSystem.GraphicsCompositor = compositor;
    }

    private Model CreateModel()
    {
        var vertices = new VertexPositionNormalTexture[Positions.Length];
        for (int i = 0; i < vertices.Length; i++)
            vertices[i] = new VertexPositionNormalTexture(Positions[i], Vector3.UnitZ, Vector2.Zero);
        var vertexBuffer = Buffer.Vertex.New(GraphicsDevice, vertices).DisposeBy(this);

        var draw = new MeshDraw
        {
            PrimitiveType = PrimitiveType.TriangleList,
            DrawCount = 3,
            StartLocation = startLocation,
            VertexBuffers = [new VertexBufferBinding(vertexBuffer, VertexPositionNormalTexture.Layout, vertices.Length)],
        };
        if (indexed)
        {
            var indexBuffer = Buffer.Index.New(GraphicsDevice, new ushort[] { 0, 1, 2, 3, 4, 5 }).DisposeBy(this);
            draw.IndexBuffer = new IndexBufferBinding(indexBuffer, false, 6);
        }

        if (indirect)
        {
            // Indexed: (index count, instance count, start index, base vertex, start instance).
            // Not indexed: (vertex count, instance count, start vertex, start instance).
            uint[] values = indexed ? [3, 1, 3, 0, 0] : [3, 1, 3, 0];
            argumentsSource = Buffer.Structured.New(GraphicsDevice, values).DisposeBy(this);
            arguments = Buffer.Argument.New(GraphicsDevice, values.Length * sizeof(uint), unorderedAccess: true).DisposeBy(this);
            argumentsWriter = new ComputeEffectShader(RenderContext.GetShared(Services))
            {
                ShaderSourceName = "IndirectArgumentsWriterTestShader",
                ThreadNumbers = new Int3(values.Length, 1, 1),
            }.DisposeBy(this);
            draw.IndirectArguments = arguments;
        }

        var material = Material.New(GraphicsDevice, new MaterialDescriptor
        {
            Attributes =
            {
                Diffuse = new MaterialDiffuseMapFeature(new ComputeColor(Color.White)),
                DiffuseModel = new MaterialDiffuseLambertModelFeature(),
                CullMode = CullMode.None,
            },
        });
        var bounds = new BoundingBox(new Vector3(-10, -10, 0), new Vector3(30, 30, 0));
        var model = new Model
        {
            new Mesh { Draw = draw, BoundingBox = bounds },
            new MaterialInstance(material),
        };
        model.BoundingBox = bounds;
        return model;
    }

    /// <summary>
    ///   Writes the draw arguments with a compute shader, as a culling pass would, and transitions them for the draw.
    /// </summary>
    private void WriteArguments(RenderDrawContext context)
    {
        if (argumentsWriter is null)
            return;

        var commandList = context.CommandList;
        commandList.ResourceBarrierTransition(argumentsSource, BarrierLayout.ShaderResource);
        commandList.ResourceBarrierTransition(arguments, BarrierLayout.UnorderedAccess);
        argumentsWriter.Parameters.Set(IndirectArgumentsWriterTestShaderKeys.Source, argumentsSource);
        argumentsWriter.Parameters.Set(IndirectArgumentsWriterTestShaderKeys.Arguments, arguments);
        ((RendererBase) argumentsWriter).Draw(context);
        commandList.ResourceBarrierTransition(arguments, BarrierLayout.IndirectArgument);
    }

    private static bool IsCovered(Color center) => center.R > 64;

    /// <summary>
    ///   Renders the scene for a few frames and returns the color at the center of the view.
    /// </summary>
    private static Color Render(bool indexed, int startLocation, bool indirect, [CallerMemberName] string testName = null)
    {
        var game = new TestMeshDrawIndirect(indexed, startLocation, indirect);
        Color center = default;
        game.Script.AddTask(async () =>
        {
            game.ScreenShotAutomationEnabled = false;

            // Render several frames so the effects compile and the mesh is drawn
            for (int i = 0; i < 10; i++)
                await game.Script.NextFrame();

            var pixels = game.view.ReadBack<Color>(game.GraphicsContext.CommandList).Wait();
            center = pixels[(Size / 2) * Size + Size / 2];
            game.Exit();
        });
        RunGameTest(game, testName);
        return center;
    }
}
