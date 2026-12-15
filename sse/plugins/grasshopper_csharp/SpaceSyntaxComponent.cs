// SSE — Space Syntax Engine | Grasshopper C# Out-of-Process CLI IPC Sample
// Standalone C# IPC bridge (no external CAD/Geometry SDK references): communicates exclusively via external `sse-cli.exe asa`
// subprocess over temporary GeoJSON FeatureCollection files.
// Author: Napat (Tan) Phasundhiae

using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.Globalization;
using System.IO;
using System.Text;
using System.Text.Json;

namespace Sse.GrasshopperIpc
{
    public static class SpaceSyntaxCliBridge
    {
        /// <summary>
        /// Invokes external `sse-cli.exe asa` out-of-process on raw 2D line segments
        /// and parses Choice, Integration, NACH, and NAIN results for the target metric radius.
        /// Inside a Grasshopper C# Script component, extract (x0, y0, x1, y1) tuples from
        /// Rhino Line/Curve endpoints before calling this helper.
        /// </summary>
        public static void SolveSegmentSyntax(
            (double x0, double y0, double x1, double y1)[] segments,
            double metricRadius,
            out List<double> outChoice,
            out List<double> outIntegration,
            out List<double> outNACH,
            out List<double> outNAIN,
            string sseCliPath = "sse-cli.exe",
            bool cleanNetwork = false)
        {
            if (segments == null)
                throw new ArgumentNullException(nameof(segments));

            outChoice = new List<double>(segments.Length);
            outIntegration = new List<double>(segments.Length);
            outNACH = new List<double>(segments.Length);
            outNAIN = new List<double>(segments.Length);

            if (segments.Length == 0)
                return;

            string token = Guid.NewGuid().ToString("N");
            string tmpDir = Path.GetTempPath();
            string inGeoJson = Path.Combine(tmpDir, $"sse_gh_in_{token}.geojson");
            string outGeoJson = Path.Combine(tmpDir, $"sse_gh_out_{token}.geojson");

            bool isGlobal = metricRadius <= 0.0 || double.IsInfinity(metricRadius) || double.IsNaN(metricRadius);
            string radiusArg = isGlobal
                ? "n"
                : Math.Round(metricRadius).ToString(CultureInfo.InvariantCulture);
            string radiusLabel = isGlobal
                ? "Rn"
                : $"R{Math.Round(metricRadius).ToString(CultureInfo.InvariantCulture)}m";

            try
            {
                WriteInputGeoJson(inGeoJson, segments);

                var psi = new ProcessStartInfo
                {
                    FileName = sseCliPath,
                    UseShellExecute = false,
                    RedirectStandardOutput = true,
                    RedirectStandardError = true,
                    CreateNoWindow = true,
                };
                psi.ArgumentList.Add("asa");
                psi.ArgumentList.Add(inGeoJson);
                psi.ArgumentList.Add("--output");
                psi.ArgumentList.Add(outGeoJson);
                psi.ArgumentList.Add("--radii");
                psi.ArgumentList.Add(radiusArg);
                if (cleanNetwork)
                {
                    psi.ArgumentList.Add("--clean");
                }

                using (Process proc = Process.Start(psi)
                    ?? throw new InvalidOperationException($"Failed to launch '{sseCliPath}'."))
                {
                    string stdout = proc.StandardOutput.ReadToEnd();
                    string stderr = proc.StandardError.ReadToEnd();
                    proc.WaitForExit();

                    if (proc.ExitCode != 0)
                    {
                        throw new InvalidOperationException(
                            $"sse-cli exited with code {proc.ExitCode}: {stderr} {stdout}".Trim());
                    }
                }

                if (!File.Exists(outGeoJson))
                {
                    throw new FileNotFoundException(
                        "sse-cli completed without writing expected GeoJSON output.", outGeoJson);
                }

                ParseOutputGeoJson(
                    outGeoJson,
                    radiusLabel,
                    outChoice,
                    outIntegration,
                    outNACH,
                    outNAIN);
            }
            finally
            {
                TryDeleteFile(inGeoJson);
                TryDeleteFile(outGeoJson);
            }
        }

        private static void WriteInputGeoJson(
            string path,
            (double x0, double y0, double x1, double y1)[] segments)
        {
            using var fs = new FileStream(path, FileMode.Create, FileAccess.Write, FileShare.None);
            using var writer = new Utf8JsonWriter(fs, new JsonWriterOptions { Indented = false });

            writer.WriteStartObject();
            writer.WriteString("type", "FeatureCollection");
            writer.WriteStartArray("features");

            for (int i = 0; i < segments.Length; i++)
            {
                var seg = segments[i];
                writer.WriteStartObject();
                writer.WriteString("type", "Feature");

                writer.WriteStartObject("properties");
                writer.WriteNumber("id", i);
                writer.WriteEndObject();

                writer.WriteStartObject("geometry");
                writer.WriteString("type", "LineString");
                writer.WriteStartArray("coordinates");

                writer.WriteStartArray();
                writer.WriteNumberValue(seg.x0);
                writer.WriteNumberValue(seg.y0);
                writer.WriteEndArray();

                writer.WriteStartArray();
                writer.WriteNumberValue(seg.x1);
                writer.WriteNumberValue(seg.y1);
                writer.WriteEndArray();

                writer.WriteEndArray();
                writer.WriteEndObject();

                writer.WriteEndObject();
            }

            writer.WriteEndArray();
            writer.WriteEndObject();
            writer.Flush();
        }

        private static void ParseOutputGeoJson(
            string path,
            string radiusLabel,
            List<double> outChoice,
            List<double> outIntegration,
            List<double> outNACH,
            List<double> outNAIN)
        {
            using FileStream fs = File.OpenRead(path);
            using JsonDocument doc = JsonDocument.Parse(fs);

            if (!doc.RootElement.TryGetProperty("features", out JsonElement features)
                || features.ValueKind != JsonValueKind.Array)
            {
                return;
            }

            string choiceKey = $"Choice_{radiusLabel}";
            string integrationKey = $"Integration_{radiusLabel}";
            string nachKey = $"NACH_{radiusLabel}";
            string nainKey = $"NAIN_{radiusLabel}";

            foreach (JsonElement feat in features.EnumerateArray())
            {
                if (!feat.TryGetProperty("properties", out JsonElement props)
                    || props.ValueKind != JsonValueKind.Object)
                {
                    continue;
                }

                outChoice.Add(ReadMetric(props, choiceKey, "Choice_"));
                outIntegration.Add(ReadMetric(props, integrationKey, "Integration_"));
                outNACH.Add(ReadMetric(props, nachKey, "NACH_"));
                outNAIN.Add(ReadMetric(props, nainKey, "NAIN_"));
            }
        }

        private static double ReadMetric(
            JsonElement props,
            string exactKey,
            string fallbackPrefix)
        {
            if (props.TryGetProperty(exactKey, out JsonElement exactVal))
                return ToDoubleOrNaN(exactVal);

            foreach (JsonProperty prop in props.EnumerateObject())
            {
                if (prop.Name.StartsWith(fallbackPrefix, StringComparison.Ordinal))
                    return ToDoubleOrNaN(prop.Value);
            }

            return double.NaN;
        }

        private static double ToDoubleOrNaN(JsonElement el)
        {
            if (el.ValueKind == JsonValueKind.Number && el.TryGetDouble(out double d))
                return d;
            return double.NaN;
        }

        private static void TryDeleteFile(string path)
        {
            try
            {
                if (!string.IsNullOrEmpty(path) && File.Exists(path))
                    File.Delete(path);
            }
            catch (IOException)
            {
                // Best-effort cleanup of temp IPC file
            }
            catch (UnauthorizedAccessException)
            {
                // Best-effort cleanup of temp IPC file
            }
        }
    }
}
