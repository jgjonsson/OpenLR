using System;
using System.Collections.Generic;
using System.Linq;
using Itinero;
using Itinero.Algorithms.Search.Hilbert;
using Itinero.Attributes;
using Itinero.Data.Network;
using Itinero.Data.Network.Edges;
using Itinero.Osm.Vehicles;
using NUnit.Framework;
using OpenLR.Model;
using OpenLR.Model.Locations;
using OpenLR.Osm;
using OpenLR.Referenced.Codecs;
using OpenLR.Referenced.Locations;
using Coordinate = Itinero.LocalGeo.Coordinate;

namespace OpenLR.Test.Referenced
{
    /// <summary>
    /// Decoder tests for the OpenLR White Paper (v1.5, chapter 12.1 "Decoder") fixes in <see cref="ReferencedLineCodec"/>
    /// and <see cref="CoderExtensions"/>. All tests use small synthetic in-memory networks so that every
    /// geometric relation the decoder depends on (vertex distances, projections, turn-backs) is explicit.
    /// </summary>
    [TestFixture]
    public class ReferencedLineDecoderWhitePaperTests
    {
        #region Fix 1 - Step 3: projection candidates

        /// <summary>
        /// White Paper 12.1, Step 2/3: "Find candidate nodes ... and candidate lines". The White Paper allows
        /// "the direct search of lines using a projection point ... even if candidate nodes are found".
        ///
        /// Network:
        ///
        ///   b1 ------------- B ------------- b2
        ///   |  (10 m north)                    \
        ///   a1 ============ A (1.4 km) ======LRP1========================= a2   (LRP1 mid-edge on A, LRP2 at a2)
        ///
        /// LRP1 lies exactly on the long edge A, ~700 m away from A's vertices. The parallel road B has a vertex
        /// (b1) only 10 m from LRP1. A pure node based candidate search therefore only finds b1 and decodes the
        /// location onto the wrong road. With <see cref="CoderProfile.UseProjectionCandidates"/> the LRP is also
        /// projected onto A, which has a perfect distance score and wins.
        /// </summary>
        [Test]
        public void Decode_LrpMidLongEdge_WithProjectionCandidates_ProjectsOntoTrueEdge()
        {
            var network = BuildProjectionNetwork();
            var lrp1Coordinate = new Coordinate(51.0000f, 4.0100f);
            var location = BuildProjectionLocation(network, lrp1Coordinate);

            var profile = new OsmCoderProfile { UseProjectionCandidates = true };
            var decoded = ReferencedLineCodec.Decode(location, new Coder(network.Db, profile));

            Assert.IsNotNull(decoded, "the location should decode once projection candidates are allowed.");

            // the location is the part of A from the projected point up to a2, nothing else.
            var edgeA = network.Edge("a1", "a2");
            Assert.AreEqual(new[] { edgeA }, decoded.Edges);
            Assert.AreEqual(Itinero.Constants.NO_VERTEX, decoded.Vertices[0],
                "the first LRP is a projection point, not a vertex.");
            Assert.AreEqual(network.Vertex("a2"), decoded.Vertices[decoded.Vertices.Length - 1]);

            // the start location is the projection of LRP1 on edge A.
            Assert.AreEqual(Math.Abs(edgeA) - 1, decoded.StartLocation.EdgeId);
            Assert.Less(Coordinate.DistanceEstimateInMeter(
                decoded.StartLocation.LocationOnNetwork(network.Db), lrp1Coordinate), 1);
        }

        /// <summary>
        /// Same network and location reference as above, without projection candidates (the original behaviour):
        /// b1 is close enough to be a "good" candidate node, the projection onto A is never considered and the
        /// location is decoded along the parallel road B. This documents why the option exists.
        /// </summary>
        [Test]
        public void Decode_LrpMidLongEdge_WithoutProjectionCandidates_SnapsToNearbyParallelRoad()
        {
            var network = BuildProjectionNetwork();
            var location = BuildProjectionLocation(network, new Coordinate(51.0000f, 4.0100f));

            var decoded = ReferencedLineCodec.Decode(location, new Coder(network.Db, new OsmCoderProfile()));

            Assert.IsNotNull(decoded);
            Assert.AreEqual(network.Vertex("b1"), decoded.Vertices[0]);
            var edgeA = Math.Abs(network.Edge("a1", "a2"));
            Assert.IsFalse(decoded.Edges.Any(e => Math.Abs(e) == edgeA),
                "without projection candidates the long edge A is never used.");
        }

        private static SyntheticNetwork BuildProjectionNetwork()
        {
            return new SyntheticNetwork()
                .Node("a1", 51.00000f, 4.0000f)
                .Node("a2", 51.00000f, 4.0200f)
                .Node("b1", 51.00009f, 4.0100f) // ~10 m north of LRP1.
                .Node("b2", 51.00009f, 4.0190f)
                .Road("a1", "a2") // the long edge A (~1.4 km), no vertex near LRP1.
                .Road("b1", "b2") // the parallel road B.
                .Road("b2", "a2") // B joins A at a2.
                .Build();
        }

        private static LineLocation BuildProjectionLocation(SyntheticNetwork network, Coordinate lrp1)
        {
            var a2 = network.Location("a2");
            return new LineLocation()
            {
                First = Lrp(lrp1, Bearing(lrp1, a2), Coordinate.DistanceEstimateInMeter(lrp1, a2)),
                Intermediate = new LocationReferencePoint[0],
                Last = Lrp(a2, Bearing(a2, network.Location("a1")), 0),
                NegativeOffsetPercentage = 0,
                PositiveOffsetPercentage = 0
            };
        }

        #endregion

        #region Fix 2 - Step 5: node based arrival at an intermediate LRP

        /// <summary>
        /// White Paper 12.1, Step 5: "The search is node based and will start at the start node of the first line
        /// and will end at the end node of the last line." For an intermediate LRP the candidate line is an
        /// *outgoing* line, so the shortest-path has to reach the start node of that line - over any incoming line.
        ///
        /// Network (spur / T-junction):
        ///
        ///                    Y
        ///                  /   \
        ///                 /     \        (loop N-X-Y-N: the only way an edge based search can turn around)
        ///               N ------- X
        ///              /  LRP2
        ///   Q ------ S
        ///   LRP3    /
        ///          A  LRP1
        ///
        /// The location runs A -> S -> N, turns back at N and runs N -> S -> Q. LRP2 (at N) points back
        /// south-west, so its candidate line is N -> S: the reverse of the line the route arrives over.
        /// A strict edge-to-edge search ending on N -> S cannot make that U-turn and either fails or detours
        /// around the N-X-Y loop. The node based arrival must decode the exact location without detour.
        /// </summary>
        [Test]
        public void Decode_IntermediateLrpReachedFromSouthWest_TurnsBackAtNodeWithoutDetour()
        {
            var network = new SyntheticNetwork()
                .Node("A", 50.998f, 3.998f)
                .Node("S", 50.999f, 3.999f)
                .Node("N", 51.000f, 4.000f)
                .Node("Q", 50.999f, 3.997f)
                .Node("X", 51.000f, 4.003f)
                .Node("Y", 51.002f, 4.003f)
                .Road("A", "S")
                .Road("S", "N") // the spur up to the intermediate LRP.
                .Road("S", "Q")
                .Road("N", "X") // loop that allows a (long) edge based turn-around.
                .Road("X", "Y")
                .Road("Y", "N")
                .Build();

            var a = network.Location("A");
            var s = network.Location("S");
            var n = network.Location("N");
            var q = network.Location("Q");

            var location = new LineLocation()
            {
                First = Lrp(a, Bearing(a, s),
                    Coordinate.DistanceEstimateInMeter(a, s) + Coordinate.DistanceEstimateInMeter(s, n)),
                Intermediate = new[]
                {
                    // LRP2 bearing points back towards S: the outgoing candidate line is N -> S.
                    Lrp(n, Bearing(n, s),
                        Coordinate.DistanceEstimateInMeter(n, s) + Coordinate.DistanceEstimateInMeter(s, q))
                },
                Last = Lrp(q, Bearing(q, s), 0),
                NegativeOffsetPercentage = 0,
                PositiveOffsetPercentage = 0
            };

            var decoded = ReferencedLineCodec.Decode(location, new Coder(network.Db, new OsmCoderProfile()));

            Assert.IsNotNull(decoded, "the turn-back at the intermediate LRP node should be decodable.");
            Assert.AreEqual(new[]
            {
                network.Vertex("A"), network.Vertex("S"), network.Vertex("N"), network.Vertex("S"), network.Vertex("Q")
            }, decoded.Vertices, "the route arrives at N and turns back, no detour around the N-X-Y loop.");
            Assert.AreEqual(new[]
            {
                network.Edge("A", "S"), network.Edge("S", "N"), network.Edge("N", "S"), network.Edge("S", "Q")
            }, decoded.Edges);
            AssertConnected(network, decoded);
        }

        #endregion

        #region Fix 3 - Step 5/7: concatenating segments that meet at a projected point

        /// <summary>
        /// White Paper 12.1, Step 7: "Concatenate shortest-path for a complete location path". When an
        /// intermediate LRP is resolved to a projection point on a line (Step 3, no candidate node nearby) both
        /// adjacent shortest-paths share that line. The segment starting at the projection point has no vertex at
        /// its start; the decoder must keep the start node of its first line (StartVertex) so the previous
        /// segment - which reaches that line over the same node - can be joined without
        /// "Cannot add a location without them having one vertex in common".
        ///
        /// Network:   A ---- U ============ M (700 m) ============ V ---- C
        ///            LRP1               LRP2 (mid-edge)                  LRP3
        /// </summary>
        [Test]
        public void Decode_IntermediateLrpProjectedMidEdge_ConcatenatesLegsOnSharedVertex()
        {
            var network = BuildConcatenationNetwork();
            var p2 = new Coordinate(51.000f, 4.005f); // mid M, ~350 m from U and V.
            var location = BuildConcatenationLocation(network, network.Location("A"), p2);

            ReferencedLine decoded = null;
            Assert.DoesNotThrow(() =>
                decoded = ReferencedLineCodec.Decode(location, new Coder(network.Db, new OsmCoderProfile())));

            Assert.IsNotNull(decoded);
            Assert.AreEqual(new[]
            {
                network.Vertex("A"), network.Vertex("U"), network.Vertex("V"), network.Vertex("C")
            }, decoded.Vertices, "the projected join point is replaced by the shared start node U of line M.");
            Assert.AreEqual(new[]
            {
                network.Edge("A", "U"), network.Edge("U", "V"), network.Edge("V", "C")
            }, decoded.Edges, "line M appears exactly once in the concatenated location.");
            AssertConnected(network, decoded);
        }

        /// <summary>
        /// White Paper 12.1, Step 5/6: if a shortest-path cannot be used, "try another pair of candidate lines".
        /// LRP1 and LRP2 both lie on line M; the best scoring pair (projection of LRP1 -> projection of LRP2) has no
        /// node between the two points, so it cannot be concatenated with the next segment (JoinsNext). The
        /// decoder must skip that pair cleanly and fall back to the next candidate (node U) instead of throwing.
        /// </summary>
        [Test]
        public void Decode_IncompatibleCandidatePair_IsSkippedAndNextPairIsUsed()
        {
            var network = BuildConcatenationNetwork();
            var p1 = new Coordinate(51.000f, 4.0003f); // on M, ~20 m east of U.
            var p2 = new Coordinate(51.000f, 4.005f); // mid M.
            var location = BuildConcatenationLocation(network, p1, p2);

            ReferencedLine decoded = null;
            Assert.DoesNotThrow(() =>
                decoded = ReferencedLineCodec.Decode(location, new Coder(network.Db, new OsmCoderProfile())));

            Assert.IsNotNull(decoded);
            Assert.IsFalse(decoded.Vertices.Contains(Itinero.Constants.NO_VERTEX),
                "the incompatible projection -> projection pair must not end up in the location.");
            Assert.AreEqual(new[] { network.Vertex("U"), network.Vertex("V"), network.Vertex("C") },
                decoded.Vertices);
            Assert.AreEqual(new[] { network.Edge("U", "V"), network.Edge("V", "C") }, decoded.Edges);
            AssertConnected(network, decoded);
        }

        /// <summary>
        /// Documents the failure mode fixed by StartVertex: segments can only be concatenated over a real shared
        /// vertex, a projection point (NO_VERTEX) is never "in common".
        /// </summary>
        [Test]
        public void ReferencedLineAdd_WithoutSharedVertex_Throws()
        {
            var network = BuildConcatenationNetwork();
            var first = new ReferencedLine
            {
                Vertices = new[] { network.Vertex("A"), network.Vertex("U") },
                Edges = new[] { network.Edge("A", "U") }
            };
            var projected = new ReferencedLine
            {
                Vertices = new[] { Itinero.Constants.NO_VERTEX, network.Vertex("V") },
                Edges = new[] { network.Edge("U", "V") }
            };

            var ex = Assert.Throws<Exception>(() => first.Add(projected));
            StringAssert.StartsWith("Cannot add a location without them having one vertex", ex.Message);
        }

        private static SyntheticNetwork BuildConcatenationNetwork()
        {
            return new SyntheticNetwork()
                .Node("A", 51.000f, 3.996f)
                .Node("U", 51.000f, 4.000f)
                .Node("V", 51.000f, 4.010f)
                .Node("C", 51.000f, 4.014f)
                .Road("A", "U")
                .Road("U", "V") // M: long line, no vertex near LRP2.
                .Road("V", "C")
                .Build();
        }

        private static LineLocation BuildConcatenationLocation(SyntheticNetwork network, Coordinate p1, Coordinate p2)
        {
            var c = network.Location("C");
            var east = Bearing(network.Location("U"), network.Location("V"));
            return new LineLocation()
            {
                First = Lrp(p1, east, Coordinate.DistanceEstimateInMeter(p1, p2)),
                Intermediate = new[] { Lrp(p2, east, Coordinate.DistanceEstimateInMeter(p2, c)) },
                Last = Lrp(c, Bearing(c, network.Location("V")), 0),
                NegativeOffsetPercentage = 0,
                PositiveOffsetPercentage = 0
            };
        }

        #endregion

        #region Fix 4 - Step 5: node based arrival at an intermediate LRP projected mid-edge (U-turn)

        /// <summary>
        /// White Paper 12.1, Step 5: "The search is node based and will start at the start node of the first line
        /// and will end at the end node of the last line." When an intermediate LRP is a projection point (Step 3)
        /// its candidate line is the line it is projected onto, in the direction of the LRP bearing. The search
        /// therefore ends at the start node of that line, which may be reached over the reverse of the same line
        /// (a U-turn at the node, past the LRP and back).
        ///
        /// Network:
        ///
        ///                                                        Y
        ///                                                        |
        ///   A ---- S =================== M (700 m) =====LRP2===== E ---- X     (loop E-X-Y-E)
        ///   LRP1   |                              (points west)
        ///          Q  LRP3
        ///
        /// The location runs A -> S -> E, turns back at E and runs E -> LRP2 -> S -> Q. LRP2 lies mid-edge on M
        /// (no node within 40 m) and points west, so its candidate line is E -> S. A strict edge-to-edge search
        /// ending on E -> S cannot turn back at E and detours around the E-X-Y loop.
        /// </summary>
        [Test]
        public void Decode_IntermediateLrpProjectedMidEdge_TurnsBackAtStartNodeOfItsLine()
        {
            var network = new SyntheticNetwork()
                .Node("A", 51.000f, 3.996f)
                .Node("S", 51.000f, 4.000f)
                .Node("E", 51.000f, 4.010f)
                .Node("Q", 50.999f, 4.000f)
                .Node("X", 51.000f, 4.013f)
                .Node("Y", 51.002f, 4.013f)
                .Road("A", "S")
                .Road("S", "E") // M: long line, LRP2 is projected onto it.
                .Road("S", "Q")
                .Road("E", "X") // loop that allows a (long) edge based turn-around.
                .Road("X", "Y")
                .Road("Y", "E")
                .Build();

            var a = network.Location("A");
            var s = network.Location("S");
            var e = network.Location("E");
            var q = network.Location("Q");
            var p2 = new Coordinate(51.000f, 4.007f); // on M, ~210 m west of E.

            var location = new LineLocation()
            {
                First = Lrp(a, Bearing(a, s),
                    Coordinate.DistanceEstimateInMeter(a, s) + Coordinate.DistanceEstimateInMeter(s, e) +
                    Coordinate.DistanceEstimateInMeter(e, p2)),
                Intermediate = new[]
                {
                    // LRP2 bearing points west, back towards S: the candidate line is E -> S.
                    Lrp(p2, Bearing(p2, s),
                        Coordinate.DistanceEstimateInMeter(p2, s) + Coordinate.DistanceEstimateInMeter(s, q))
                },
                Last = Lrp(q, Bearing(q, s), 0),
                NegativeOffsetPercentage = 0,
                PositiveOffsetPercentage = 0
            };

            var profile = new OsmCoderProfile { UseProjectionCandidates = true };
            var decoded = ReferencedLineCodec.Decode(location, new Coder(network.Db, profile));

            Assert.IsNotNull(decoded, "the U-turn at the start node of the projected LRP's line should be decodable.");
            Assert.AreEqual(new[]
            {
                network.Vertex("A"), network.Vertex("S"), network.Vertex("E"), network.Vertex("S"), network.Vertex("Q")
            }, decoded.Vertices, "the route turns back at E, no detour around the E-X-Y loop.");
            Assert.AreEqual(new[]
            {
                network.Edge("A", "S"), network.Edge("S", "E"), network.Edge("E", "S"), network.Edge("S", "Q")
            }, decoded.Edges);
            AssertConnected(network, decoded);

            var expected = Coordinate.DistanceEstimateInMeter(a, s) + 2 * Coordinate.DistanceEstimateInMeter(s, e) +
                           Coordinate.DistanceEstimateInMeter(s, q);
            Assert.AreEqual(expected, decoded.Length(network.Db), 5);
        }

        #endregion

        #region Fix 5 - Step 6: length of the path between two LRPs

        /// <summary>
        /// White Paper 12.1, Step 6: "the length of the path between two subsequent LRPs" is checked against the DNP.
        /// For an intermediate LRP on a node, the route of the leg ending there still contains the candidate line of
        /// that LRP (its outgoing line, stripped once the leg is chosen). That line belongs to the next leg. When it
        /// is long, counting it makes every route of the leg look far too long and the location cannot be decoded.
        ///
        /// Network:   A ======== (2 km) ======== N ======== (2 km) ======== C
        ///            LRP1                      LRP2                       LRP3
        ///
        /// With <see cref="CoderProfile.MeasureLegLengthBetweenLrps"/> the leg A -> N is measured as 2 km and matches
        /// its DNP.
        /// </summary>
        [Test]
        public void Decode_IntermediateLrpNodeWithLongOutgoingLine_MeasuresLegBetweenLrps()
        {
            var network = BuildLongLinesNetwork();
            var location = BuildLongLinesLocation(network);

            var profile = new OsmCoderProfile { MeasureLegLengthBetweenLrps = true };
            var decoded = ReferencedLineCodec.Decode(location, new Coder(network.Db, profile));

            Assert.IsNotNull(decoded, "the leg A -> N matches its DNP once N -> C is not counted.");
            Assert.AreEqual(new[] { network.Vertex("A"), network.Vertex("N"), network.Vertex("C") }, decoded.Vertices);
            Assert.AreEqual(new[] { network.Edge("A", "N"), network.Edge("N", "C") }, decoded.Edges);
            AssertConnected(network, decoded);
        }

        /// <summary>
        /// Same network and location reference without the option (the original behaviour): the leg A -> N is measured
        /// including N -> C (4 km against a DNP of 2 km), it is rejected and the location does not decode. This
        /// documents why the option exists.
        /// </summary>
        [Test]
        public void Decode_IntermediateLrpNodeWithLongOutgoingLine_WithoutOption_CountsNextLineAndFails()
        {
            var network = BuildLongLinesNetwork();
            var location = BuildLongLinesLocation(network);

            var decoded = ReferencedLineCodec.Decode(location, new Coder(network.Db, new OsmCoderProfile()));

            Assert.IsNull(decoded);
        }

        private static SyntheticNetwork BuildLongLinesNetwork()
        {
            return new SyntheticNetwork()
                .Node("A", 51.000f, 4.000f)
                .Node("N", 51.018f, 4.000f) // ~2 km north of A.
                .Node("C", 51.036f, 4.000f) // ~2 km north of N.
                .Road("A", "N")
                .Road("N", "C")
                .Build();
        }

        private static LineLocation BuildLongLinesLocation(SyntheticNetwork network)
        {
            var a = network.Location("A");
            var n = network.Location("N");
            var c = network.Location("C");
            return new LineLocation()
            {
                First = Lrp(a, Bearing(a, n), Coordinate.DistanceEstimateInMeter(a, n)),
                Intermediate = new[] { Lrp(n, Bearing(n, c), Coordinate.DistanceEstimateInMeter(n, c)) },
                Last = Lrp(c, Bearing(c, n), 0),
                NegativeOffsetPercentage = 0,
                PositiveOffsetPercentage = 0
            };
        }

        /// <summary>
        /// White Paper 12.1, Step 6, for an intermediate LRP that is a projection point (Step 3, no node within the
        /// candidate radius). Both legs touch the line the LRP is projected onto:
        /// - the leg ending at the LRP is measured up to the projection point (its line is not stripped, it ends
        ///   mid-line);
        /// - the leg starting at the LRP is measured from the projection point, not from the start node of the line
        ///   (that start node is only put in place afterwards so the legs can be concatenated, Step 7).
        ///
        /// Network:   A -- U =================== M (~3.2 km) =================== LRP2 -- V -- C
        ///            LRP1                                                     (~210 m)     LRP3
        ///
        /// With <see cref="CoderProfile.MeasureLegLengthBetweenLrps"/> both legs match their DNPs exactly.
        /// </summary>
        [Test]
        public void Decode_IntermediateLrpProjectedOnLongLine_MeasuresLegsToAndFromProjectionPoint()
        {
            var network = BuildLongProjectedLineNetwork();
            var location = BuildLongProjectedLineLocation(network);

            var profile = new OsmCoderProfile { MeasureLegLengthBetweenLrps = true };
            var decoded = ReferencedLineCodec.Decode(location, new Coder(network.Db, profile));

            Assert.IsNotNull(decoded, "both legs match their DNP when measured between the LRPs.");
            Assert.AreEqual(new[]
            {
                network.Vertex("A"), network.Vertex("U"), network.Vertex("V"), network.Vertex("C")
            }, decoded.Vertices, "the projected join point is replaced by the shared start node U of line M.");
            Assert.AreEqual(new[]
            {
                network.Edge("A", "U"), network.Edge("U", "V"), network.Edge("V", "C")
            }, decoded.Edges);
            AssertConnected(network, decoded);
        }

        /// <summary>
        /// Same network and location reference without the option (the original behaviour): the leg LRP2 -> C is
        /// measured from U, the start node of M (~3.4 km against a DNP of ~490 m), every pair is rejected and the
        /// location does not decode. This documents why the option exists.
        /// </summary>
        [Test]
        public void Decode_IntermediateLrpProjectedOnLongLine_WithoutOption_MeasuresFromLineStartAndFails()
        {
            var network = BuildLongProjectedLineNetwork();
            var location = BuildLongProjectedLineLocation(network);

            var decoded = ReferencedLineCodec.Decode(location, new Coder(network.Db, new OsmCoderProfile()));

            Assert.IsNull(decoded);
        }

        private static SyntheticNetwork BuildLongProjectedLineNetwork()
        {
            return new SyntheticNetwork()
                .Node("A", 51.000f, 3.996f)
                .Node("U", 51.000f, 4.000f) // ~280 m east of A.
                .Node("V", 51.000f, 4.045f) // ~3.2 km east of U.
                .Node("C", 51.000f, 4.049f) // ~280 m east of V.
                .Road("A", "U")
                .Road("U", "V") // M: long line, LRP2 is projected onto it near V.
                .Road("V", "C")
                .Build();
        }

        private static LineLocation BuildLongProjectedLineLocation(SyntheticNetwork network)
        {
            var a = network.Location("A");
            var u = network.Location("U");
            var v = network.Location("V");
            var c = network.Location("C");
            var p2 = new Coordinate(51.000f, 4.042f); // on M, ~210 m west of V: no node within 40 m.
            return new LineLocation()
            {
                First = Lrp(a, Bearing(a, u),
                    Coordinate.DistanceEstimateInMeter(a, u) + Coordinate.DistanceEstimateInMeter(u, p2)),
                Intermediate = new[]
                {
                    Lrp(p2, Bearing(u, v),
                        Coordinate.DistanceEstimateInMeter(p2, v) + Coordinate.DistanceEstimateInMeter(v, c))
                },
                Last = Lrp(c, Bearing(c, v), 0),
                NegativeOffsetPercentage = 0,
                PositiveOffsetPercentage = 0
            };
        }

        #endregion

        #region Defaults

        /// <summary>
        /// The White Paper options are opt-in: a default profile keeps the original decoder behaviour for existing
        /// users. The "without option" tests above rely on these defaults.
        /// </summary>
        [Test]
        public void CoderProfile_WhitePaperOptions_AreOffByDefault()
        {
            var profile = new OsmCoderProfile();

            Assert.IsFalse(profile.UseProjectionCandidates, "Step 3 projection candidates must be opt-in.");
            Assert.IsFalse(profile.MeasureLegLengthBetweenLrps, "Step 6 leg length between LRPs must be opt-in.");
        }


        #endregion

        #region Helpers

        private static LocationReferencePoint Lrp(Coordinate coordinate, float bearing, float distanceToNext)
        {
            return new LocationReferencePoint()
            {
                Coordinate = new Model.Coordinate { Latitude = coordinate.Latitude, Longitude = coordinate.Longitude },
                Bearing = (int)Math.Round(bearing) % 360,
                DistanceToNext = (int)Math.Round(distanceToNext),
                FormOfWay = FormOfWay.SingleCarriageWay,
                FuntionalRoadClass = FunctionalRoadClass.Frc4,
                LowestFunctionalRoadClassToNext = FunctionalRoadClass.Frc4
            };
        }

        private static float Bearing(Coordinate from, Coordinate towards)
        {
            return BearingEncoder.EncodeBearing(new List<Coordinate> { from, towards });
        }

        /// <summary>
        /// Asserts every decoded edge connects the vertices around it (projection points excepted).
        /// </summary>
        private static void AssertConnected(SyntheticNetwork network, ReferencedLine line)
        {
            Assert.AreEqual(line.Vertices.Length, line.Edges.Length + 1);
            for (var i = 0; i < line.Edges.Length; i++)
            {
                var edge = network.Db.Network.GetEdge((uint)(Math.Abs(line.Edges[i]) - 1));
                var from = line.Edges[i] > 0 ? edge.From : edge.To;
                var to = line.Edges[i] > 0 ? edge.To : edge.From;
                if (line.Vertices[i] != Itinero.Constants.NO_VERTEX)
                {
                    Assert.AreEqual(from, line.Vertices[i], $"edge {i} does not start at vertex {i}.");
                }
                if (line.Vertices[i + 1] != Itinero.Constants.NO_VERTEX)
                {
                    Assert.AreEqual(to, line.Vertices[i + 1], $"edge {i} does not end at vertex {i + 1}.");
                }
            }
        }

        /// <summary>
        /// Builds a small in-memory router db with named nodes and residential (FRC4) two-way roads.
        /// Vertex ids change when the db is sorted, use <see cref="Vertex"/> and <see cref="Edge"/> to look them up.
        /// </summary>
        private sealed class SyntheticNetwork
        {
            private readonly Dictionary<string, Coordinate> _nodes = new Dictionary<string, Coordinate>();
            private readonly List<(string from, string to)> _roads = new List<(string from, string to)>();

            public RouterDb Db { get; private set; }

            public SyntheticNetwork Node(string name, float latitude, float longitude)
            {
                _nodes.Add(name, new Coordinate(latitude, longitude));
                return this;
            }

            public SyntheticNetwork Road(string from, string to)
            {
                _roads.Add((from, to));
                return this;
            }

            public SyntheticNetwork Build()
            {
                var db = new RouterDb();
                db.AddSupportedVehicle(Vehicle.Car);

                var ids = new Dictionary<string, uint>();
                uint id = 0;
                foreach (var node in _nodes)
                {
                    db.Network.AddVertex(id, node.Value.Latitude, node.Value.Longitude);
                    ids[node.Key] = id++;
                }

                var residential = new AttributeCollection();
                residential.AddOrReplace("highway", "residential");
                var profileId = (ushort)db.EdgeProfiles.Add(residential);
                var metaId = db.EdgeMeta.Add(new AttributeCollection());

                foreach (var (from, to) in _roads)
                {
                    db.Network.AddEdge(ids[from], ids[to], new EdgeData()
                    {
                        Distance = Coordinate.DistanceEstimateInMeter(_nodes[from], _nodes[to]),
                        MetaId = metaId,
                        Profile = profileId
                    }, null);
                }

                db.Sort(); // required by the hilbert based vertex search used for candidate nodes.
                this.Db = db;
                return this;
            }

            public Coordinate Location(string name) => _nodes[name];

            public uint Vertex(string name)
            {
                var c = _nodes[name];
                for (uint v = 0; v < this.Db.Network.VertexCount; v++)
                {
                    if (Itinero.LocalGeo.Coordinate.DistanceEstimateInMeter(this.Db.Network.GetVertex(v), c) < 1)
                    {
                        return v;
                    }
                }
                throw new KeyNotFoundException($"No vertex for node {name}.");
            }

            /// <summary>
            /// Returns the directed edge id (+/- (id + 1)) going from -> to.
            /// </summary>
            public long Edge(string from, string to)
            {
                var vFrom = this.Vertex(from);
                var vTo = this.Vertex(to);
                var enumerator = this.Db.Network.GetEdgeEnumerator(vFrom);
                while (enumerator.MoveNext())
                {
                    if (enumerator.To == vTo)
                    {
                        return enumerator.IdDirected();
                    }
                }
                throw new KeyNotFoundException($"No edge {from} -> {to}.");
            }
        }

        #endregion
    }
}

