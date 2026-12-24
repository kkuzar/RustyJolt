// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Physics/Body/Body.h>
#include <Jolt/Physics/Collision/ActiveEdges.h>
#include <Jolt/Physics/Collision/InternalEdgeRemovingCollector.h>
#include <Jolt/Physics/Collision/ManifoldBetweenTwoFaces.h>
#include <Jolt/Physics/Collision/TransformedShape.h>

using Face = CollideShapeResult::Face;

/// Records only the result of inDraw, and not what it draws
template <class D>
static auto sRecord(In &i, const D &inDraw)
{
	size_t n = i.mWords.size();
	auto v = inDraw();
	i.mWords.resize(n);
	sPush(i.mWords, v);
	return v;
}

/// The same for the number of points and the points
template <class D>
static Array<Vec3> sPoints(In &i, const D &inDraw)
{
	size_t n = i.mWords.size();
	Array<Vec3> points = inDraw();
	i.mWords.resize(n);
	sPush(i.mWords, uint32(points.size()));
	for (Vec3 p : points)
		sPush(i.mWords, p);
	return points;
}

static Vec3 sGrid(In &i, int inMax)	{ int x = i.Int(-inMax, inMax), y = i.Int(-inMax, inMax), z = i.Int(-inMax, inMax); return Vec3(float(x), float(y), float(z)); }

/// Convex polygons with 3 to 12 points, rectangles with integer coordinates, any 0 to 6 points, points on one line,
/// and points with NaN or infinity
static Face sFace(In &i, float inY)
{
	Array<Vec3> points = sPoints(i, [&i, inY]() {
		Array<Vec3> p;
		int kind = i.Int(0, 9);
		if (kind < 4)
		{
			int n = i.Int(3, 12);
			float radius = i.Range(0.5f, 2.0f), x = i.Range(-0.5f, 0.5f), z = i.Range(-0.5f, 0.5f), start = i.Range(0, 6);
			Vec3 tilt_axis = i.Dir();
			Quat tilt = Quat::sRotation(tilt_axis, kind == 0? i.Range(0, 1.5f) : 0.01f);
			for (int v = 0; v < n; ++v)
				p.push_back(tilt * (Quat::sRotation(Vec3::sAxisY(), start + 2.0f * JPH_PI * float(v) / float(n)) * Vec3(radius, 0, 0)) + Vec3(x, inY, z));
		}
		else if (kind < 7)
		{
			float x = float(i.Int(-2, 1)), z = float(i.Int(-2, 1)), sx = float(i.Int(1, 3)), sz = float(i.Int(1, 3));
			p = { Vec3(x, inY, z), Vec3(x, inY, z + sz), Vec3(x + sx, inY, z + sz), Vec3(x + sx, inY, z) };
		}
		else
		{
			int n = i.Int(0, 6);
			Vec3 d = sGrid(i, 1);
			for (int v = 0; v < n; ++v)
				p.push_back(kind == 7? i.V3(-1, 1) : kind == 8? float(i.Int(-2, 2)) * d : sGrid(i, 2));
			if (kind == 9 && n > 0)
			{
				size_t v = size_t(i.Int(0, n - 1));
				int component = i.Int(0, 2);
				p[v].SetComponent(component, i.Int(0, 1) == 0? NAN : INFINITY);
			}
		}
		return p;
	});
	Face f;
	for (Vec3 v : points)
		f.push_back(v);
	return f;
}

static void sResult(Out &o, const ContactPoints &inPoints)	{ o(uint32(inPoints.size())); for (Vec3 v : inPoints) o(v); }

/// The input is a list with a point on 1 and a point on 2 in turn
static void sPrune(Out &o, Vec3Arg inAxis, const Array<Vec3> &inPoints)
{
	ContactPoints p1, p2;
	for (size_t v = 0; v < inPoints.size(); v += 2) { p1.push_back(inPoints[v]); p2.push_back(inPoints[v + 1]); }
	PruneContactPoints(inAxis, p1, p2);
	sResult(o, p1); sResult(o, p2);
}

static Register sManifold("phys.manifold", {
	{ "prune", [](In &i, Out &o) {
		// Equal values are frequent, also of all points
		Vec3 axis = i.Dir();
		int kind = i.Int(0, 4);
		Array<Vec3> points = sPoints(i, [&i, axis, kind]() {
			int n = i.Int(0, 3) == 0? i.Int(5, 64) : i.Int(5, 10);
			Array<Vec3> p;
			for (int v = 0; v < n; ++v)
			{
				Vec3 a = kind == 0? i.V3(-1, 1) : sGrid(i, kind - 1), b = kind == 0? i.V3(-1, 1) : a - 0.125f * float(i.Int(0, 2)) * axis;
				if (kind == 4 && i.Int(0, 7) == 0)
				{
					int component = i.Int(0, 2);
					a.SetComponent(component, i.Int(0, 1) == 0? NAN : INFINITY);
				}
				p.push_back(a);
				p.push_back(b);
			}
			return p;
		});
		sPrune(o, axis, points); } },
	{ "prune_small", [](In &i, Out &o) {
		// Distances and depths around the minimum of 1 mm
		Vec3 axis = i.Dir();
		sPrune(o, axis, sPoints(i, [&i, axis]() {
			Array<Vec3> p;
			for (int v = 0; v < 8; ++v)
			{
				Vec3 a = i.V3(-0.003f, 0.003f);
				p.push_back(a);
				p.push_back(a - i.Range(0, 0.004f) * axis);
			}
			return p;
		})); } },
	{ "prune_line", [](In &i, Out &o) {
		// All points are on one line, except for rounding errors
		Vec3 axis = i.Dir();
		sPrune(o, axis, sPoints(i, [&i, axis]() {
			Array<Vec3> p;
			Vec3 origin = i.V3(-1, 1), direction = i.V3(-1, 1);
			for (int v = 0; v < 8; ++v)
			{
				Vec3 a = origin + i.Range(-1, 1) * direction;
				p.push_back(a);
				p.push_back(a - 0.1f * axis);
			}
			return p;
		})); } },
	{ "faces", [](In &i, Out &o) {
		for (int k = 0; k < 8; ++k)
		{
			Vec3 c1 = i.V3(-1, 1), c2 = i.V3(-1, 1), axis = sRecord(i, [&i]() { int kind = i.Int(0, 11); return kind < 4? i.V3(-1, 1) : Vec3(0, kind == 4? 0.0f : kind < 8? 1.0f : -2.0f, 0); });
			float distance = i.Range(0.001f, 0.3f);
			Face f1 = sFace(i, 0.1f), f2 = sFace(i, -0.1f);
			// The second call adds to the result of the first
			ContactPoints p1, p2;
			ManifoldBetweenTwoFaces(c1, c2, axis, distance, f1, f2, p1, p2);
			if (p1.size() <= 32)
				ManifoldBetweenTwoFaces(c2, c1, -axis, 10.0f, f2, f1, p1, p2);
			sResult(o, p1); sResult(o, p2);
		} } },
	{ "faces_edge_on", [](In &i, Out &o) {
		// The cosine of the angle between the axis and the normal is around 1.0e-3
		for (int k = 0; k < 4; ++k)
		{
			float slope = i.Range(-0.004f, 0.004f);
			Vec3 axis = sRecord(i, [slope]() { return Vec3(1, slope, 0); });
			Face f[2];
			for (Face &face : f)
				for (Vec3 v : sPoints(i, [&i, slope]() {
					float x = i.Range(-1, 0), y = slope * i.Range(-0.5f, 0.5f), z = i.Range(-1, 0), size = i.Range(1, 2);
					return Array<Vec3> { Vec3(x, y, z), Vec3(x, y, z + size), Vec3(x + size, y, z + size), Vec3(x + size, y, z) };
				}))
					face.push_back(v);
			ContactPoints p1, p2;
			ManifoldBetweenTwoFaces(Vec3::sReplicate(7), Vec3::sReplicate(8), axis, 2.0f, f[0], f[1], p1, p2);
			sResult(o, p1); sResult(o, p2);
		} } },
});

static Register sActiveEdges("phys.active_edges", {
	{ "is_edge_active", [](In &i, Out &o) {
		for (int k = 0; k < 8; ++k)
		{
			Vec3 a = i.Dir(), b = i.Dir(), e = i.V3(-1, 1);
			float cos = i.Range(-1, 1);
			for (Vec3 n : { b, a, -a, (a + 0.01f * b).Normalized(), (0.01f * b - a).Normalized(), (0.02f * b - a).Normalized(), Vec3::sNaN() })
				o(ActiveEdges::IsEdgeActive(a, n, Vec3::sZero(), cos), ActiveEdges::IsEdgeActive(a, n, e, cos), ActiveEdges::IsEdgeActive(n, a, -e, cos), ActiveEdges::IsEdgeActive(a, n, a.Cross(n), 0.996195f));
		} } },
	{ "fix_normal", [](In &i, Out &o) {
		for (int k = 0; k < 4; ++k)
		{
			Vec3 v0 = i.V3(-1, 1), v1 = i.V3(-1, 1), d = i.V3(-1, 1), movement = i.V3(-1, 1);
			Vec3 v2 = sRecord(i, [&i, v0, v1]() { return i.Int(0, 7) == 0? v0 + 2.0f * (v1 - v0) : i.V3(-1, 1); });
			Vec3 triangle_normal = (v1 - v0).Cross(v2 - v0);
			float u = i.Range(0, 1), v = i.Range(0, 1);
			uint8 active = uint8(i.Int(0, 6));
			Vec3 centre = (v0 + v1 + v2) / 3.0f;
			for (Vec3 p : { v0, v1, v2, v0 + u * (v1 - v0), v1 + u * (v2 - v1), v2 + u * (v0 - v2), centre, centre + v * (v0 - centre), d, Vec3::sNaN() })
				for (Vec3 n : { d, triangle_normal + 0.01f * d, triangle_normal + 0.001f * d, Vec3::sNaN() })
					for (Vec3 m : { Vec3::sZero(), movement })
						o(ActiveEdges::FixNormal(v0, v1, v2, triangle_normal, active, p, n, m));
		} } },
	{ "fix_normal_epsilon", [](In &i, Out &o) {
		// Barycentric coordinates around the limit of 1.0e-4, near the edges and the vertices
		Vec3 v[] = { i.V3(-1, 1), i.V3(-1, 1), i.V3(-1, 1) }, d = i.V3(-1, 1);
		Vec3 triangle_normal = (v[1] - v[0]).Cross(v[2] - v[0]);
		float u = i.Range(0.1f, 0.9f);
		for (uint8 active = 1; active < 7; ++active)
			for (int e = 0; e < 3; ++e)
				for (float epsilon : { 0.5e-4f, 1.5e-4f })
				{
					Vec3 a = v[e], ab = v[(e + 1) % 3] - a, ac = v[(e + 2) % 3] - a;
					o(ActiveEdges::FixNormal(v[0], v[1], v[2], triangle_normal, active, a + u * ab + epsilon * ac, d, Vec3::sZero()));
					o(ActiveEdges::FixNormal(v[0], v[1], v[2], triangle_normal, active, a + 0.5f * epsilon * (ab + ac), d, Vec3::sZero()));
				} } },
});

/// Writes each hit with the state at that moment
class LogCollector : public CollideShapeCollector
{
public:
	explicit		LogCollector(Out &inOut)						: mOut(inOut) { }

	virtual void	Reset() override								{ CollideShapeCollector::Reset(); mOut(1000); }
	virtual void	OnBody(const Body &) override					{ mOut(1001); }
	virtual void	OnBodyEnd() override							{ mOut(1002); }
	virtual void	AddHit(const CollideShapeResult &inHit) override
	{
		mOut(inHit.mSubShapeID2.GetValue(), GetContext()->mBodyID.GetIndex());
		if (-inHit.mPenetrationDepth < GetEarlyOutFraction())
			UpdateEarlyOutFraction(-inHit.mPenetrationDepth);
	}

	Out &			mOut;
};

static Register sInternalEdges("phys.internal_edges", {
	{ "hits", [](In &i, Out &o) {
		LogCollector log(o);
		log.ResetEarlyOutFraction(5.0f);
		InternalEdgeRemovingCollector collector(log, sRecord(i, [&i]() { return i.Int(0, 1) == 0? 1.0e-8f : 0.3f; }));
		o(collector.GetEarlyOutFraction());
		static const Body &body = Body::sFixedToWorld;
		TransformedShape context[3];
		uint32 count = 0;
		for (int b = i.Int(1, 3); b > 0; --b)
		{
			collector.OnBody(body);
			// Many hits are more than the local memory of C++ can hold: 32 results and 128 vertices
			int kind = i.Int(0, 7), n = sRecord(i, [&i, kind]() { return kind == 0? i.Int(33, 60) : i.Int(0, 8); });
			for (int h = 0; h < n; ++h)
			{
				// The shape changes while hits of the previous one wait
				int c = i.Int(0, 2);
				context[c].mBodyID = BodyID(uint32(c));
				collector.SetContext(&context[c]);

				CollideShapeResult r;
				Array<Vec3> face = sPoints(i, [&i, kind]() {
					Array<Vec3> p;
					int num = i.Int(0, 9) == 0? i.Int(0, 2) : i.Int(3, 5);
					for (int v = 0; v < num; ++v)
						p.push_back(kind == 0? i.V3(-9, 9) : sGrid(i, 1));
					if (kind == 7 && num > 0 && i.Int(0, 3) == 0)
						p[size_t(num - 1)].SetX(NAN);
					return p;
				});
				for (Vec3 v : face)
					r.mShape2Face.push_back(v);
				r.mContactPointOn2 = sRecord(i, [&i, &face]() {
					int where = i.Int(0, 3), last = int(face.size()) - 1;
					Vec3 p = i.V3(-1, 1);
					if (last < 0 || where == 3)
						return p;
					Vec3 a = face[size_t(i.Int(0, last))], b = face[size_t(i.Int(0, last))];
					return where == 0? a : where == 1? 0.5f * (a + b) : a + 0.01f * p;
				});
				r.mPenetrationAxis = sRecord(i, [&i, &face]() {
					int direction = i.Int(0, 3);
					Vec3 axis = i.V3(-1, 1);
					if (face.size() < 3 || direction == 0)
						return axis;
					Vec3 normal = (face[1] - face[0]).Cross(face[2] - face[0]);
					return direction == 1? normal : direction == 2? -normal : 0.001f * axis - normal;
				});
				r.mPenetrationDepth = sRecord(i, [&i, kind]() { int depth = i.Int(0, 5); return depth < 5? 0.25f * float(depth) : kind == 7? NAN : -0.0f; });
				r.mSubShapeID1.SetValue(uint32(i.Int(0, 3)) / 3); // Mostly 0
				r.mSubShapeID2.SetValue(count++);
				collector.AddHit(r);
				o(collector.GetEarlyOutFraction());
			}
			int end = i.Int(0, 3);
			if (end == 0)
				collector.Reset();
			if (end == 1)
				collector.Flush();
			else
				collector.OnBodyEnd();
			o(collector.GetEarlyOutFraction());
		} } },
	{ "limits", [](In &i, Out &o) {
		// The same inputs as above, with values around each limit of the algorithm
		LogCollector log(o);
		log.ResetEarlyOutFraction(5.0f);
		InternalEdgeRemovingCollector collector(log, sRecord(i, []() { return 1.0e-8f; }));
		o(collector.GetEarlyOutFraction());
		TransformedShape context;
		context.mBodyID = BodyID(0);
		collector.SetContext(&context);
		uint32 count = 0;
		int num_bodies = sRecord(i, []() { return 16; });
		// The face contact takes the point that the last hit of an earlier body in the first place had, as the unchanged
		// memory of `hits` gave it. The first of all has none, so it has a defined start value
		static Vec3 sLastPoint = Vec3::sZero();
		for (int b = 0; b < num_bodies; ++b)
		{
			collector.OnBody(Body::sFixedToWorld);
			CollideShapeResult hits[2];
			int n = 0;
			size_t recorded = i.mWords.size();

			// A square of 1 m, 1 cm or 0.5 mm. The normal of the last is too short.
			static const float cScale[] = { 1.0f, 1.0f, 1.0f, 0.01f, 0.0005f };
			float scale = cScale[i.Int(0, 4)];
			int start = i.Int(0, 3), which = i.Int(0, 7);
			Vec3 square[4];
			for (int v = 0; v < 4; ++v)
			{
				int corner = (start + v) & 3;
				square[v] = scale * Vec3(corner == 1 || corner == 2? 1.0f : 0.0f, 0, corner >= 2? 1.0f : 0.0f);
			}
			int e = i.Int(0, 3);

			// A face contact voids one or two vertices of the square, or misses them by little. Not always for this body.
			if (which != 0)
			{
				CollideShapeResult &r = hits[n++];
				int first = i.Int(0, 1), num = i.Int(1, 2);
				static const float cOffset[] = { 0.0f, 0.5e-4f, 1.5e-4f };
				float offset = cOffset[i.Int(0, 2)];
				for (int v = 0; v < 3; ++v)
					r.mShape2Face.push_back(v < num? square[(e + first + v) & 3] + Vec3(0, offset, 0) : Vec3(9, 0, v == 1? 9.0f : -9.0f));
				Vec3 edge = r.mShape2Face[1] - r.mShape2Face[0];
				Vec3 normal = edge.Cross(r.mShape2Face[2] - r.mShape2Face[0]).Normalized();
				// The angle is 0 or around 1 degree
				float tangent = i.Int(0, 1) == 0? 0.0f : i.Range(0.0165f, 0.0205f);
				r.mPenetrationAxis = -(normal + tangent * edge.Normalized());
				r.mContactPointOn2 = sLastPoint;
			}

			// Then a hit near an edge of the square, or near its end
			if (which != 1)
			{
				CollideShapeResult &r = hits[n++];
				for (Vec3 v : square)
					r.mShape2Face.push_back(v);
				if (i.Int(0, 1) == 0)
					r.mShape2Face.push_back(square[0]);
				static const float cFraction[] = { 0.5e-6f, 3.0e-5f, 0.5f, 1.0f - 3.0e-5f, 1.0f - 0.5e-6f };
				static const float cHeight[] = { 0.0f, 0.5f, 3.0f };
				float fraction = cFraction[i.Int(0, 4)], height = cHeight[i.Int(0, 2)];
				r.mContactPointOn2 = square[e] + fraction * (square[(e + 1) & 3] - square[e]) + Vec3(0, height, 0);
				r.mPenetrationAxis = Vec3(1, 0, 0);
				if (n == 1)
					sLastPoint = r.mContactPointOn2;
			}

			i.mWords.resize(recorded);
			sPush(i.mWords, 0); sPush(i.mWords, n);
			for (CollideShapeResult *r = hits; r < hits + n; ++r)
			{
				sPush(i.mWords, 0);
				sPush(i.mWords, uint32(r->mShape2Face.size()));
				for (Vec3 v : r->mShape2Face)
					sPush(i.mWords, v);
				sPush(i.mWords, r->mContactPointOn2); sPush(i.mWords, r->mPenetrationAxis); sPush(i.mWords, r->mPenetrationDepth = 0.25f);
				sPush(i.mWords, 0);
				r->mSubShapeID1.SetValue(0);
				r->mSubShapeID2.SetValue(count++);
				collector.AddHit(*r);
				o(collector.GetEarlyOutFraction());
			}
			sPush(i.mWords, 2);
			collector.OnBodyEnd();
			o(collector.GetEarlyOutFraction());
		} } },
});
