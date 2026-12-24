// Copyright (c) .NET Foundation and Contributors (https://dotnetfoundation.org/ & https://stride3d.net) and Tebjan Halm
// Distributed under the MIT license. See the LICENSE.md file in the project root for more information.
using Stride.Core.Mathematics;
using Stride.Graphics;
using Buffer = Stride.Graphics.Buffer;

namespace Stride.Rendering
{
    /// <summary>
    /// Contains information for model instancing. Used by the <see cref="InstancingRenderFeature"/>
    /// </summary>
    public class RenderInstancing
    {
        public int InstanceCount;
        public int ModelTransformUsage;

        // Data
        public Matrix[] WorldMatrices;
        public Matrix[] WorldInverseMatrices;

        /// <summary> The version of the matrices, which grows each time they change. </summary>
        public int Version;

        /// <summary> The version of the matrices that <see cref="InstanceWorldBuffer"/> holds, or -1 when it holds none. </summary>
        public int UploadedVersion = -1;

        // GPU buffers
        public bool BuffersManagedByUser;
        public Buffer InstanceWorldBuffer;
        public Buffer InstanceWorldInverseBuffer;
    }
}
