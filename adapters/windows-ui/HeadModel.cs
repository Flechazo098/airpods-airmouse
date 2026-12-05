using System.Globalization;
using System.IO;
using System.Numerics;

namespace AirPodsCalibration;

internal sealed class HeadModel(
    Vector3[] vertices, HeadModel.Triangle[] faces, HeadModel.Stroke[] strokes, HeadModel.Edge[] outline)
{
    internal readonly record struct Triangle(int A, int B, int C);
    internal readonly record struct Stroke(int A, int B, byte Opacity);
    internal readonly record struct Edge(int A, int B, int Face, int Other);

    internal Vector3[] Vertices { get; } = vertices;
    internal Triangle[] Faces { get; } = faces;
    internal Stroke[] Strokes { get; } = strokes;
    internal Edge[] Outline { get; } = outline;

    internal static HeadModel Load(Stream stream)
    {
        using var reader = new StreamReader(stream);
        var vertices = new List<Vector3>();
        var faces = new List<Triangle>();
        var strokes = new List<Stroke>();
        var outline = new Dictionary<(int, int), Edge>();
        string group = "";
        while (reader.ReadLine() is { } line)
        {
            var fields = line.Split((char[]?)null, StringSplitOptions.RemoveEmptyEntries);
            if (fields.Length == 0) continue;
            switch (fields[0])
            {
                case "g" when fields.Length > 1:
                    group = fields[1];
                    break;
                case "v" when fields.Length >= 4:
                    vertices.Add(new Vector3(ReadNumber(fields[1]), ReadNumber(fields[2]), ReadNumber(fields[3])));
                    break;
                case "f" when fields.Length >= 4:
                    var polygon = fields.Skip(1).Select(token => Index(token, vertices.Count)).ToArray();
                    var face = faces.Count;
                    for (var i = 1; i < polygon.Length - 1; i++)
                        faces.Add(new Triangle(polygon[0], polygon[i], polygon[i + 1]));
                    if (group == "head_surface")
                    {
                        for (var i = 0; i < polygon.Length; i++)
                        {
                            var a = polygon[i];
                            var b = polygon[(i + 1) % polygon.Length];
                            var key = (Math.Min(a, b), Math.Max(a, b));
                            outline[key] = outline.TryGetValue(key, out var existing)
                                ? existing with { Other = face }
                                : new Edge(a, b, face, -1);
                        }
                    }
                    break;
                case "l" when fields.Length >= 3:
                    var opacity = group switch
                    {
                        "lid_rim" => (byte)206,
                        "feature" => (byte)177,
                        "lid_fold" => (byte)144,
                        "detail" => (byte)52,
                        _ => (byte)110
                    };
                    var previous = Index(fields[1], vertices.Count);
                    for (var i = 2; i < fields.Length; i++)
                    {
                        var current = Index(fields[i], vertices.Count);
                        strokes.Add(new Stroke(previous, current, opacity));
                        previous = current;
                    }
                    break;
            }
        }
        if (vertices.Count == 0 || faces.Count == 0 || strokes.Count == 0)
            throw new InvalidDataException("The calibration OBJ must contain vertices, faces and wireframe lines.");
        return new HeadModel(vertices.ToArray(), faces.ToArray(), strokes.ToArray(), outline.Values.ToArray());
    }

    private static float ReadNumber(string text)
    {
        var value = float.Parse(text, NumberStyles.Float, CultureInfo.InvariantCulture);
        return float.IsFinite(value) ? value : throw new InvalidDataException("Non-finite OBJ coordinate.");
    }

    private static int Index(string text, int count)
    {
        var number = int.Parse(text.Split('/')[0], CultureInfo.InvariantCulture);
        var index = number > 0 ? number - 1 : count + number;
        if (number == 0 || (uint)index >= (uint)count)
            throw new InvalidDataException("Invalid vertex index in calibration OBJ.");
        return index;
    }
}
