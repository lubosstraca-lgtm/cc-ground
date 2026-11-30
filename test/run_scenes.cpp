// Ground classification on synthetic scenes with known terrain.
//
// CI: the new engine must reach the limits below on every scene.
// Benchmark (local): -DBENCH_OLD compares with the engine of cc-normals (GroundCore renamed to the
// namespace groundold), -DBENCH_TREESEG with the terrain of TreeSeg (segmentation of the forest).
#include "GroundCore.h"
#include "scenes.h"

#ifdef BENCH_OLD
#include "GroundCoreOld.h"
#endif
#ifdef BENCH_TREESEG
#include "TreeSegCore.h"
#endif

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

using namespace scenes;

struct Score
{
	double recall = 0;        // truth ground points classified as ground
	size_t falseObj = 0;      // objects higher than objMin above the terrain classified as ground
	size_t falseNoise = 0;    // noise / ghosts classified as ground
	double rmse = 0, p99 = 0; // terrain model at the truth ground points (m)
	double bias = 0;          // mean model - terrain
	double bad = 0;           // fraction of truth ground points with a model error above 0.1 m
	double secs = 0;
};

// objects at the very foot (wall foot, root collar) within the tolerance are not scored
static Score score(const Scene& s, const std::vector<uint8_t>& ground, const std::vector<float>& hag, double secs, double objMin)
{
	Score r;
	size_t tg = 0, hit = 0;
	std::vector<double> err;
	for (size_t i = 0; i < s.size(); ++i)
	{
		const uint8_t c = s.cat[i];
		const bool g = ground[i] != 0;
		if (c == C_GROUND)
		{
			++tg;
			hit += g;
			if (i % 7 == 0)
			{
				const double x = s.xyz[3 * i], y = s.xyz[3 * i + 1], z = s.xyz[3 * i + 2];
				err.push_back((z - hag[i]) - s.terrain(x, y));
			}
		}
		else if (c == C_OBJECT)
		{
			const double x = s.xyz[3 * i], y = s.xyz[3 * i + 1], z = s.xyz[3 * i + 2];
			if (z - s.terrain(x, y) > objMin)
				r.falseObj += g;
		}
		else if (c == C_NOISE || c == C_GHOST)
			r.falseNoise += g;
	}
	r.recall = tg ? double(hit) / double(tg) : 0;
	double se = 0, sb = 0;
	std::vector<double> ab;
	size_t nb = 0;
	for (double e : err)
	{
		se += e * e;
		sb += e;
		ab.push_back(std::fabs(e));
		nb += std::fabs(e) > 0.1;
	}
	if (!err.empty())
	{
		r.rmse = std::sqrt(se / double(err.size()));
		r.bias = sb / double(err.size());
		r.bad = double(nb) / double(err.size());
		std::sort(ab.begin(), ab.end());
		r.p99 = ab[size_t(0.99 * double(ab.size() - 1))];
	}
	r.secs = secs;
	return r;
}

static void print(const char* scene, const char* method, const Score& r, size_t n)
{
	printf("%-18s %-21s recall %6.2f %%  false obj %5zu  noise %4zu  model rmse %5.3f p99 %5.3f bias %+6.3f >10cm %5.2f %%  %5.2f s (%zu pts)\n", scene,
	       method, 100 * r.recall, r.falseObj, r.falseNoise, r.rmse, r.p99, r.bias, 100 * r.bad, r.secs, n);
}

static double now()
{
	return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

enum Preset
{
	P_EXTERIOR,
	P_INTERIOR,
	P_FOREST
};

// the same values as the presets of the plugin (kPresets in GroundDialog.cpp)
static groundcore::Params preset(Preset p)
{
	groundcore::Params g;
	switch (p)
	{
	case P_EXTERIOR:
		break;
	case P_INTERIOR:
		g.window = 6.0;
		g.maxStep = 0.25;
		g.tolerance = 0.06;
		g.below = 0.15;
		g.minLevelArea = 25.0;
		break;
	case P_FOREST:
		g.cell = 0.25;
		g.window = 4.0;
		g.maxStep = 0.5;
		g.maxDrop = 1.0;
		g.tolerance = 0.15;
		g.below = 0.3;
		g.maxSlopeDeg = 55.0;
		g.minLevelArea = 25.0;
		g.refineUpper = 0.05;
		break;
	}
	return g;
}

struct Limits
{
	double recall, p99;
	size_t falseObj, falseNoise;
	size_t falseObjNoNormals; // without normals the foot of a wall can't be told from the ground
};

int main(int argc, char** argv)
{
	const bool verbose = argc > 1 && std::strcmp(argv[1], "-v") == 0;
	int fails = 0;
	struct Case
	{
		Scene s;
		Preset p;
		Limits lim;
	};
	std::vector<Case> cases;
	cases.push_back({building(), P_EXTERIOR, {0.995, 0.01, 0, 0, 0}});
	cases.push_back({terraces(), P_EXTERIOR, {0.995, 0.02, 0, 0, 2000}});
	cases.push_back({embankment(), P_EXTERIOR, {0.99, 0.08, 0, 0, 0}});
	cases.push_back({interior(true), P_INTERIOR, {0.995, 0.01, 0, 0, 0}});
	cases.push_back({interior(false), P_INTERIOR, {0.995, 0.01, 0, 0, 0}});
	cases.push_back({forest(), P_FOREST, {0.995, 0.03, 0, 5, 100}});

	for (Case& c : cases)
	{
		const Scene& s = c.s;
		const size_t n = s.size();
		std::vector<uint8_t> excl(n, 0);
		for (size_t i = 0; i < n; ++i)
			excl[i] = s.cat[i] == C_GHOST;
		for (int withN = 1; withN >= 0; --withN)
		{
			groundcore::Params gp = preset(c.p);
			gp.trajectory = &s.traj;
			gp.exclude = excl.data();
			gp.useNormals = withN;
			groundcore::NormalZ nz;
			if (withN)
				nz = [&s](size_t i) { return s.nrm[3 * i + 2]; };
			const double t0 = now();
			const groundcore::Result R = groundcore::classify(s.xyz.data(), n, nz, gp);
			const double t1 = now();
			if (!R.ok)
			{
				printf("%s: failed %s\n", s.name.c_str(), R.error.c_str());
				++fails;
				continue;
			}
			if (verbose)
				printf("%s", R.log.c_str());
			const double objMin = std::max(0.1, gp.tolerance + 0.05);
			const Score r = score(s, R.ground, R.hag, t1 - t0, objMin);
			print(s.name.c_str(), withN ? "new (normals)" : "new (no normals)", r, n);
			const bool bad = r.recall < c.lim.recall || r.p99 > c.lim.p99 || r.falseObj > (withN ? c.lim.falseObj : c.lim.falseObjNoNormals) || r.falseNoise > c.lim.falseNoise;
			if (bad)
			{
				printf("  FAIL: limits recall >= %.3f, p99 <= %.3f, false obj <= %zu, noise <= %zu\n", c.lim.recall, c.lim.p99, withN ? c.lim.falseObj : c.lim.falseObjNoNormals,
				       c.lim.falseNoise);
				++fails;
			}
#ifdef BENCH_OLD
			{
				groundold::Params op;
				op.cell = gp.cell;
				op.window = gp.window;
				op.maxStep = gp.maxStep;
				op.maxDrop = gp.maxDrop;
				op.tolerance = gp.tolerance;
				op.below = gp.below;
				op.maxSlopeDeg = gp.maxSlopeDeg;
				op.useNormals = gp.useNormals;
				op.minLevelArea = gp.minLevelArea;
				op.trajectory = &s.traj;
				const double a = now();
				const groundold::Result O = groundold::classify(s.xyz.data(), n, nz, op);
				const double bt = now();
				if (O.ok)
					print(s.name.c_str(), withN ? "cc-normals (normals)" : "cc-normals (no nrm)", score(s, O.ground, O.hag, bt - a, objMin), n);
			}
#endif
#ifdef BENCH_TREESEG
			if (!withN)
			{
				treeseg::Params tp;
				const double a = now();
				const treeseg::Result T = treeseg::segment(s.xyz.data(), n, tp);
				const double bt = now();
				std::vector<uint8_t> tg(n);
				for (size_t i = 0; i < n; ++i)
					tg[i] = T.cls[i] == treeseg::CLS_GROUND;
				print(s.name.c_str(), "TreeSeg (segment)", score(s, tg, T.hag, bt - a, objMin), n);
			}
#endif
		}
	}

	// ---- external terrain (airborne lidar, 1 pt/m2, 0.25 m higher) fills a place the SLAM cloud did not see
	for (int replace = 0; replace <= 1; ++replace)
	{
		Scene s0 = building(), s;
		s.terrain = s0.terrain;
		for (size_t i = 0; i < s0.size(); ++i)
		{
			const double x = s0.xyz[3 * i], y = s0.xyz[3 * i + 1];
			if (x > 12 && x < 19 && y > 8 && y < 15)
				continue; // hidden from the SLAM scanner
			for (int d = 0; d < 3; ++d)
			{
				s.xyz.push_back(s0.xyz[3 * i + d]);
				s.nrm.push_back(s0.nrm[3 * i + d]);
			}
			s.cat.push_back(s0.cat[i]);
		}
		std::vector<float> ext;
		std::mt19937 rng(5);
		std::normal_distribution<float> N(0.f, 0.03f);
		for (double x = -20; x <= 30; x += 1.0)
			for (double y = -20; y <= 26; y += 1.0)
				if (!(x > -0.5 && x < 10.5 && y > -0.5 && y < 6.5))
					ext.insert(ext.end(), {float(x), float(y), float(s.terrain(x, y) + 0.25) + N(rng)});
		groundcore::External E;
		E.xyz = ext.data();
		E.n = ext.size() / 3;
		E.replace = replace != 0;
		groundcore::Params gp;
		const groundcore::Result R = groundcore::classify(s.xyz.data(), s.size(), [&s](size_t i) { return s.nrm[3 * i + 2]; }, gp, &E);
		double hidden = 0, seen = 0;
		for (double x = -9; x < 19; x += 0.37)
			for (double y = -9; y < 15; y += 0.41)
			{
				if (x > -0.5 && x < 10.5 && y > -0.5 && y < 6.5)
					continue;
				const double e = std::fabs(double(R.dtm.height(x, y)) - s.terrain(x, y));
				if (x > 13 && x < 18 && y > 9 && y < 14)
					hidden = std::max(hidden, e);
				else if (!(x > 11 && x < 20 && y > 7 && y < 16))
					seen = std::max(seen, e);
			}
		printf("external terrain (%s): offset %.3f m, worst error hidden %.3f m, seen %.3f m\n", replace ? "replace" : "gaps", R.externalOffset, hidden,
		       seen);
		if (!R.externalUsed || std::fabs(R.externalOffset + 0.25) > 0.02 || hidden > 0.08 || seen > (replace ? 0.10 : 0.02))
			++fails;
	}

	// ---- model from already classified points
	{
		Scene s = building();
		std::vector<uint8_t> g(s.size());
		for (size_t i = 0; i < s.size(); ++i)
			g[i] = s.cat[i] == C_GROUND;
		const groundcore::Raster D = groundcore::modelFromGround(s.xyz.data(), s.size(), g.data(), 0.5, 2.0);
		double worst = 0;
		for (double x = -9; x < 19; x += 0.37)
			for (double y = -9; y < 15; y += 0.41)
			{
				if (x > -0.5 && x < 10.5 && y > -0.5 && y < 6.5)
					continue;
				worst = std::max(worst, std::fabs(double(D.height(x, y)) - s.terrain(x, y)));
			}
		printf("modelFromGround: %d x %d cells, worst error %.3f m\n", D.nx, D.ny, worst);
		if (worst > 0.03)
			++fails;
	}
	printf(fails ? "FAILED: %d\n" : "all ok\n", fails);
	return fails ? 1 : 0;
}
