using System.Numerics;

namespace AirPodsCalibration;

// The faces are written only to the depth buffer. Visible OBJ lines are written to alpha.
internal sealed class HeadRasterizer(HeadModel model)
{
    private readonly Projected[] vertices = new Projected[model.Vertices.Length];
    private readonly bool[] frontFacing = new bool[model.Faces.Length];
    private float[] depth = [];
    private byte[] coverage = [];
    private int width;
    private int height;
    private float lineRadius;

    private readonly record struct Projected(float X, float Y, float InverseDepth);

    internal void Draw(int pixelWidth, int pixelHeight, float yaw, float pitch, uint ink, uint[] pixels)
    {
        width = pixelWidth;
        height = pixelHeight;
        var length = width * height;
        if (depth.Length != length)
        {
            depth = new float[length];
            coverage = new byte[length];
        }
        Array.Clear(depth);
        Array.Clear(coverage);
        lineRadius = Math.Clamp(height / 175f, .75f, 2f) * .59f;

        const float radians = MathF.PI / 180f;
        var rotation = Quaternion.CreateFromYawPitchRoll(yaw * radians, -pitch * radians, 0);
        var camera = new Vector3(0, 1.12f, 6.55f);
        var forward = Vector3.Normalize(new Vector3(0, 1.02f, .045f) - camera);
        var right = Vector3.Normalize(Vector3.Cross(forward, Vector3.UnitY));
        var up = Vector3.Cross(right, forward);
        var focal = MathF.Min(height * 1.8f, width * 2.05f);
        for (var i = 0; i < vertices.Length; i++)
        {
            var position = Vector3.Transform(model.Vertices[i], rotation) - camera;
            var inverseDepth = 1 / Vector3.Dot(position, forward);
            vertices[i] = new Projected(
                width * .5f + focal * Vector3.Dot(position, right) * inverseDepth,
                height * .49f - focal * Vector3.Dot(position, up) * inverseDepth,
                inverseDepth);
        }

        for (var i = 0; i < model.Faces.Length; i++)
        {
            var face = model.Faces[i];
            var a = vertices[face.A];
            var b = vertices[face.B];
            var c = vertices[face.C];
            var area = Edge(a, b, c.X, c.Y);
            frontFacing[i] = area < 0;
            if (MathF.Abs(area) > .0001f) DrawDepth(a, b, c, area);
        }
        foreach (var line in model.Strokes)
            DrawLine(vertices[line.A], vertices[line.B], line.Opacity);
        foreach (var edge in model.Outline)
        {
            if (edge.Other >= 0 && frontFacing[edge.Face] == frontFacing[edge.Other]) continue;
            var middle = (model.Vertices[edge.A] + model.Vertices[edge.B]) * .5f;
            if (MathF.Abs(middle.X) < .60f && middle.Y is > .18f and < 1.32f && middle.Z > .72f) continue;
            DrawLine(vertices[edge.A], vertices[edge.B], 225);
        }

        var red = (ink >> 16) & 255;
        var green = (ink >> 8) & 255;
        var blue = ink & 255;
        for (var i = 0; i < length; i++)
        {
            var alpha = (uint)coverage[i];
            pixels[i] = (alpha << 24) | (red * alpha / 255 << 16) |
                (green * alpha / 255 << 8) | (blue * alpha / 255);
        }
    }

    private static float Edge(Projected a, Projected b, float x, float y) =>
        (b.X - a.X) * (y - a.Y) - (b.Y - a.Y) * (x - a.X);

    private void DrawDepth(Projected a, Projected b, Projected c, float area)
    {
        var left = Math.Max(0, (int)MathF.Floor(MathF.Min(a.X, MathF.Min(b.X, c.X))));
        var right = Math.Min(width - 1, (int)MathF.Ceiling(MathF.Max(a.X, MathF.Max(b.X, c.X))));
        var top = Math.Max(0, (int)MathF.Floor(MathF.Min(a.Y, MathF.Min(b.Y, c.Y))));
        var bottom = Math.Min(height - 1, (int)MathF.Ceiling(MathF.Max(a.Y, MathF.Max(b.Y, c.Y))));
        var inverseArea = 1 / area;
        for (var y = top; y <= bottom; y++)
        for (var x = left; x <= right; x++)
        {
            var first = Edge(b, c, x + .5f, y + .5f) * inverseArea;
            var second = Edge(c, a, x + .5f, y + .5f) * inverseArea;
            var third = 1 - first - second;
            if (first < 0 || second < 0 || third < 0) continue;
            var value = first * a.InverseDepth + second * b.InverseDepth + third * c.InverseDepth;
            var index = y * width + x;
            depth[index] = MathF.Max(depth[index], value);
        }
    }

    private void DrawLine(Projected a, Projected b, byte opacity)
    {
        var dx = b.X - a.X;
        var dy = b.Y - a.Y;
        var squaredLength = dx * dx + dy * dy;
        if (squaredLength < .0001f) return;
        var radius = lineRadius + .55f;
        var left = Math.Max(0, (int)MathF.Floor(MathF.Min(a.X, b.X) - radius));
        var right = Math.Min(width - 1, (int)MathF.Ceiling(MathF.Max(a.X, b.X) + radius));
        var top = Math.Max(0, (int)MathF.Floor(MathF.Min(a.Y, b.Y) - radius));
        var bottom = Math.Min(height - 1, (int)MathF.Ceiling(MathF.Max(a.Y, b.Y) + radius));
        for (var y = top; y <= bottom; y++)
        for (var x = left; x <= right; x++)
        {
            var ax = x + .5f - a.X;
            var ay = y + .5f - a.Y;
            var along = Math.Clamp((ax * dx + ay * dy) / squaredLength, 0, 1);
            var distanceX = ax - along * dx;
            var distanceY = ay - along * dy;
            var squared = distanceX * distanceX + distanceY * distanceY;
            if (squared >= radius * radius) continue;
            var index = y * width + x;
            var lineDepth = a.InverseDepth + along * (b.InverseDepth - a.InverseDepth);
            // Allow a small depth bias for a stroke adjacent to its own face.
            if (lineDepth + .0007f < depth[index]) continue;
            var alpha = (byte)(opacity * MathF.Min(1, radius - MathF.Sqrt(squared)));
            coverage[index] = Math.Max(coverage[index], alpha);
        }
    }
}
