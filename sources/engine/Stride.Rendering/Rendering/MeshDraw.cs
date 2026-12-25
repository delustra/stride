// Copyright (c) .NET Foundation and Contributors (https://dotnetfoundation.org/ & https://stride3d.net) and Silicon Studio Corp. (https://www.siliconstudio.co.jp)
// Distributed under the MIT license. See the LICENSE.md file in the project root for more information.

using Stride.Core;
using Stride.Graphics;

namespace Stride.Rendering
{
    // Need to add support for fields in auto data converter
    [DataContract]
    public class MeshDraw
    {
        public PrimitiveType PrimitiveType;

        public int DrawCount;

        public int StartLocation;

        public VertexBufferBinding[] VertexBuffers;

        public IndexBufferBinding IndexBuffer;

        /// <summary>
        /// A Buffer holding the draw arguments, or <c>null</c> to draw <see cref="DrawCount"/> from <see cref="StartLocation"/>.
        /// </summary>
        /// <remarks>
        /// The arguments are those of <see cref="CommandList.DrawIndexedInstanced(Buffer, int)"/> when the mesh has an
        /// <see cref="IndexBuffer"/>, else those of <see cref="CommandList.DrawInstanced(Buffer, int)"/>; their instance count
        /// replaces <see cref="RenderMesh.InstanceCount"/>. The Buffer needs <see cref="BufferFlags.ArgumentBuffer"/> (see
        /// <see cref="Graphics.Buffer.Argument"/>). After a GPU write, transition it to <see cref="BarrierLayout.IndirectArgument"/>
        /// before the mesh is drawn. With adjacent-edge-average tessellation, the index count must count the generated
        /// indices: 12 per triangle. Set it before the mesh is first drawn: tessellated and deformed meshes draw a copy
        /// of this <see cref="MeshDraw"/> made at that time. Frustum culling still uses <see cref="Mesh.BoundingBox"/>, which
        /// must cover all the geometry the arguments can draw.
        /// </remarks>
        [DataMemberIgnore]
        public Buffer IndirectArguments;

        /// <summary>
        /// The byte offset of the draw arguments in <see cref="IndirectArguments"/>.
        /// </summary>
        [DataMemberIgnore]
        public int IndirectArgumentsOffset;
    }
}
