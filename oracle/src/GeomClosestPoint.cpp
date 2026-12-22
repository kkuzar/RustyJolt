// SPDX-FileCopyrightText: 2026 kuzar
// SPDX-License-Identifier: MIT

#include "Oracle.h"
#include <Jolt/Geometry/ClosestPoint.h>

/// N points for a feature: often degenerate, nearly degenerate, with the origin on an edge or a face, or with -0
template <int N> static void sPoints(In &i, int inCase, Vec3 (&outPoints)[N])
{
	In raw(i.Bits());
	float scale = inCase < 8? 1.0f : (inCase < 16? 1.0e-3f : 100.0f);
	Vec3 start = raw.V3(-1, 1), dir = raw.V3(-1, 1), dir2 = raw.V3(-1, 1);
	for (Vec3 &p : outPoints)
	{
		float s = raw.Range(-1, 1), t = raw.Range(-1, 1);
		Vec3 noise = raw.V3(-1, 1);
		switch (inCase & 7)
		{
		case 0: // Any
		case 1:
			p = noise;
			break;
		case 2: // Small integers: duplicates, right angles, features through the origin, 0 and -0
		case 3:
			{
				int x = raw.Int(-1, 1), y = raw.Int(-1, 1), z = raw.Int(-1, 1);
				p = Vec3(float(x), float(y), float(z));
				if (raw.Int(0, 1) == 0)
					p = -p;
			}
			break;
		case 4: // On a line
			p = start + s * dir + 1.0e-6f * noise;
			break;
		case 5: // On a plane
			p = start + s * dir + t * dir2;
			break;
		case 6: // On a plane through the origin
			p = s * dir + t * dir2;
			break;
		case 7: // Close together
			p = start + 1.0e-3f * noise;
			break;
		}
		p *= scale;
		sPush(i.mWords, p);
	}
}

static constexpr int cNumCases = 24;

static Register sClosestPoint("geom.closest_point", {
	{ "line", [](In &i, Out &o) {
		for (int c = 0; c < cNumCases; ++c)
		{
			Vec3 p[2];
			sPoints(i, c, p);
			float u, v;
			uint32 set;
			bool valid = ClosestPoint::GetBaryCentricCoordinates(p[0], p[1], u, v);
			Vec3 q = ClosestPoint::GetClosestPointOnLine(p[0], p[1], set);
			o(valid, u, v, q, set);
		} } },
	{ "triangle", [](In &i, Out &o) {
		for (int c = 0; c < cNumCases; ++c)
		{
			Vec3 p[3];
			sPoints(i, c, p);
			float u, v, w;
			uint32 set1, set2;
			bool valid = ClosestPoint::GetBaryCentricCoordinates(p[0], p[1], p[2], u, v, w);
			Vec3 q1 = ClosestPoint::GetClosestPointOnTriangle(p[0], p[1], p[2], set1);
			Vec3 q2 = ClosestPoint::GetClosestPointOnTriangle<true>(p[0], p[1], p[2], set2);
			o(valid, u, v, w, q1, set1, q2, set2);
		} } },
	{ "tetrahedron", [](In &i, Out &o) {
		for (int c = 0; c < cNumCases; ++c)
		{
			Vec3 p[4];
			sPoints(i, c, p);
			uint32 set1, set2;
			Vec3 q1 = ClosestPoint::GetClosestPointOnTetrahedron(p[0], p[1], p[2], p[3], set1);
			Vec3 q2 = ClosestPoint::GetClosestPointOnTetrahedron<true>(p[0], p[1], p[2], p[3], set2);
			o(q1, set1, q2, set2);
		} } },
});
