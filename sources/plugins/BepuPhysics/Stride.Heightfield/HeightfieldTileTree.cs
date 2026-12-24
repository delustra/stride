// Copyright (c) .NET Foundation and Contributors (https://dotnetfoundation.org/ & https://stride3d.net)
// Distributed under the MIT license. See the LICENSE.md file in the project root for more information.

using System.Numerics;

namespace Stride.Heightfield;

/// <summary>
/// A tile of the heightfield plane: a block of quads that shares the vertices of the whole plane.
/// </summary>
/// <param name="Index">The index of the tile in its tree, the same in every frame.</param>
/// <param name="CellX">The first cell of the tile on the X axis.</param>
/// <param name="CellY">The first cell of the tile on the Z axis.</param>
/// <param name="QuadsX">The number of quads on the X axis.</param>
/// <param name="QuadsY">The number of quads on the Z axis.</param>
/// <param name="Stride">The size of a quad, in cells.</param>
/// <param name="FinerSides">The sides whose neighbor has quads of half the size, as <see cref="HeightfieldTileTree"/> side bits.</param>
internal readonly record struct HeightfieldTile(int Index, int CellX, int CellY, int QuadsX, int QuadsY, int Stride, int FinerSides);

/// <summary>
/// The quadtree of the tiles of a heightfield plane. Each level doubles the size of the tiles and of their quads.
/// </summary>
internal sealed class HeightfieldTileTree
{
    /// <summary>The number of quads on a side of a tile that the edge of the plane does not cut.</summary>
    public const int TileQuads = 16;

    public const int SideMinX = 1, SideMaxX = 2, SideMinY = 4, SideMaxY = 8;

    private readonly int cells;
    private readonly int topLevel;
    private readonly int uniformLevel;
    private readonly int[] levelOffsets;
    // The level of the selected tile over each tile of level 0
    private readonly byte[] levelMap;
    private readonly List<(int Level, int X, int Y)> leaves = [];

    /// <param name="cells">The number of cells on a side of the plane.</param>
    public HeightfieldTileTree(int cells)
    {
        this.cells = cells;

        int rootLevel = 0;
        while ((TileQuads << rootLevel) < cells)
            rootLevel++;

        // A quad of 2^level cells must end on the edge of the plane
        topLevel = Math.Min(rootLevel, BitOperations.TrailingZeroCount(cells));
        uniformLevel = Math.Max(0, rootLevel - 3);

        levelOffsets = new int[rootLevel + 2];
        for (int level = 0; level <= rootLevel; level++)
            levelOffsets[level + 1] = levelOffsets[level] + Side(level) * Side(level);

        levelMap = new byte[Side(0) * Side(0)];
    }

    /// <summary>
    /// Selects tiles of one size with quads of one cell, at most eight tiles on a side.
    /// </summary>
    public void SelectUniform(List<HeightfieldTile> tiles)
    {
        tiles.Clear();
        int side = Side(uniformLevel);
        for (int y = 0; y < side; y++)
        {
            for (int x = 0; x < side; x++)
                tiles.Add(CreateTile(uniformLevel, x, y, stride: 1, finerSides: 0));
        }
    }

    /// <summary>
    /// Selects tiles whose size grows with the distance to the eye. Two neighbors differ by one level at most.
    /// </summary>
    /// <param name="eyeX">The position of the eye on the X axis, in cells.</param>
    /// <param name="eyeY">The position of the eye on the Z axis, in cells.</param>
    /// <param name="eyeHeight">The distance of the eye above or below the heightfield, in cells.</param>
    /// <param name="splitDistance">A tile closer to the eye than this many times its size is split in four.</param>
    public void Select(float eyeX, float eyeY, float eyeHeight, float splitDistance, List<HeightfieldTile> tiles)
    {
        leaves.Clear();
        int side = Side(topLevel);
        for (int y = 0; y < side; y++)
        {
            for (int x = 0; x < side; x++)
                Visit(topLevel, x, y, eyeX, eyeY, eyeHeight, splitDistance);
        }

        // Split the tiles that have a neighbor two levels finer, until none is left
        bool changed;
        do
        {
            changed = false;
            for (int i = 0; i < leaves.Count; i++)
            {
                var (level, x, y) = leaves[i];
                if (level < 2 || MinNeighborLevel(level, x, y) >= level - 1)
                    continue;

                leaves[i] = leaves[^1];
                leaves.RemoveAt(leaves.Count - 1);
                i--;
                AddChildren(level, x, y);
                changed = true;
            }
        } while (changed);

        tiles.Clear();
        foreach (var (level, x, y) in leaves)
        {
            int finerSides = 0;
            if (level > 0)
            {
                if (NeighborLevel(level, x, y, SideMinX) < level) finerSides |= SideMinX;
                if (NeighborLevel(level, x, y, SideMaxX) < level) finerSides |= SideMaxX;
                if (NeighborLevel(level, x, y, SideMinY) < level) finerSides |= SideMinY;
                if (NeighborLevel(level, x, y, SideMaxY) < level) finerSides |= SideMaxY;
            }
            tiles.Add(CreateTile(level, x, y, 1 << level, finerSides));
        }
    }

    /// <summary>
    /// Builds the triangle list of a tile. The indices are relative to the first vertex of the tile,
    /// in a plane whose vertices are stored row by row.
    /// </summary>
    /// <param name="lineWidth">The number of vertices in a row of the plane.</param>
    public static int[] BuildIndices(int lineWidth, in HeightfieldTile tile)
    {
        int stride = tile.Stride;
        int half = stride / 2;
        var indices = new List<int>(tile.QuadsX * tile.QuadsY * 6);

        for (int y = 0; y < tile.QuadsY; y++)
        {
            for (int x = 0; x < tile.QuadsX; x++)
            {
                int a = y * stride * lineWidth + x * stride;
                int b = a + stride;
                int c = a + stride * lineWidth;
                int d = c + stride;

                bool finerMinX = x == 0 && (tile.FinerSides & SideMinX) != 0;
                bool finerMaxX = x == tile.QuadsX - 1 && (tile.FinerSides & SideMaxX) != 0;
                bool finerMinY = y == 0 && (tile.FinerSides & SideMinY) != 0;
                bool finerMaxY = y == tile.QuadsY - 1 && (tile.FinerSides & SideMaxY) != 0;

                if (!(finerMinX || finerMaxX || finerMinY || finerMaxY))
                {
                    indices.AddRange([b, d, c, b, c, a]);
                    continue;
                }

                // A fan around the center of the quad, which takes the middle vertex of each side shared with a finer tile
                int center = a + half * lineWidth + half;
                AddFanSide(indices, center, b, d, finerMaxX ? b + half * lineWidth : -1);
                AddFanSide(indices, center, d, c, finerMaxY ? c + half : -1);
                AddFanSide(indices, center, c, a, finerMinX ? a + half * lineWidth : -1);
                AddFanSide(indices, center, a, b, finerMinY ? a + half : -1);
            }
        }

        return indices.ToArray();
    }

    private static void AddFanSide(List<int> indices, int center, int from, int to, int middle)
    {
        if (middle < 0)
        {
            indices.AddRange([center, from, to]);
        }
        else
        {
            indices.AddRange([center, from, middle, center, middle, to]);
        }
    }

    private int Side(int level)
    {
        int tileCells = TileQuads << level;
        return (cells + tileCells - 1) / tileCells;
    }

    private HeightfieldTile CreateTile(int level, int x, int y, int stride, int finerSides)
    {
        int tileCells = TileQuads << level;
        int cellX = x * tileCells;
        int cellY = y * tileCells;
        int quadsX = (Math.Min(cellX + tileCells, cells) - cellX) / stride;
        int quadsY = (Math.Min(cellY + tileCells, cells) - cellY) / stride;
        return new HeightfieldTile(levelOffsets[level] + y * Side(level) + x, cellX, cellY, quadsX, quadsY, stride, finerSides);
    }

    private void Visit(int level, int x, int y, float eyeX, float eyeY, float eyeHeight, float splitDistance)
    {
        int tileCells = TileQuads << level;
        if (level > 0)
        {
            float minX = x * tileCells;
            float minY = y * tileCells;
            float maxX = Math.Min(minX + tileCells, cells);
            float maxY = Math.Min(minY + tileCells, cells);
            float dx = Math.Max(Math.Max(minX - eyeX, eyeX - maxX), 0);
            float dy = Math.Max(Math.Max(minY - eyeY, eyeY - maxY), 0);
            float distanceSquared = dx * dx + dy * dy + eyeHeight * eyeHeight;
            float split = splitDistance * tileCells;
            if (distanceSquared < split * split)
            {
                int childSide = Side(level - 1);
                for (int childY = y * 2; childY < Math.Min(y * 2 + 2, childSide); childY++)
                {
                    for (int childX = x * 2; childX < Math.Min(x * 2 + 2, childSide); childX++)
                        Visit(level - 1, childX, childY, eyeX, eyeY, eyeHeight, splitDistance);
                }
                return;
            }
        }

        AddLeaf(level, x, y);
    }

    private void AddChildren(int level, int x, int y)
    {
        int childSide = Side(level - 1);
        for (int childY = y * 2; childY < Math.Min(y * 2 + 2, childSide); childY++)
        {
            for (int childX = x * 2; childX < Math.Min(x * 2 + 2, childSide); childX++)
                AddLeaf(level - 1, childX, childY);
        }
    }

    private void AddLeaf(int level, int x, int y)
    {
        leaves.Add((level, x, y));

        int side = Side(0);
        int endX = Math.Min((x + 1) << level, side);
        int endY = Math.Min((y + 1) << level, side);
        for (int mapY = y << level; mapY < endY; mapY++)
            levelMap.AsSpan(mapY * side + (x << level), endX - (x << level)).Fill((byte)level);
    }

    private int MinNeighborLevel(int level, int x, int y)
    {
        return Math.Min(
            Math.Min(NeighborLevel(level, x, y, SideMinX), NeighborLevel(level, x, y, SideMaxX)),
            Math.Min(NeighborLevel(level, x, y, SideMinY), NeighborLevel(level, x, y, SideMaxY)));
    }

    // The lowest level among the tiles along one side, or the level of the tile itself on the edge of the plane
    private int NeighborLevel(int level, int x, int y, int tileSide)
    {
        int side = Side(0);
        int startX = x << level, endX = Math.Min((x + 1) << level, side);
        int startY = y << level, endY = Math.Min((y + 1) << level, side);

        int min = level;
        if (tileSide is SideMinX or SideMaxX)
        {
            int mapX = tileSide == SideMinX ? startX - 1 : endX;
            if (mapX < 0 || mapX >= side)
                return level;
            for (int mapY = startY; mapY < endY; mapY++)
                min = Math.Min(min, levelMap[mapY * side + mapX]);
        }
        else
        {
            int mapY = tileSide == SideMinY ? startY - 1 : endY;
            if (mapY < 0 || mapY >= side)
                return level;
            for (int mapX = startX; mapX < endX; mapX++)
                min = Math.Min(min, levelMap[mapY * side + mapX]);
        }
        return min;
    }
}
