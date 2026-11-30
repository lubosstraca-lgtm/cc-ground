#include "GroundCore.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <limits>
#include <sstream>
#include <thread>

namespace groundcore
{
namespace
{

constexpr float kNaN = std::numeric_limits<float>::quiet_NaN();

template <class F>
void parallelFor(size_t n, int threads, F&& f)
{
	unsigned nt = threads > 0 ? unsigned(threads) : std::max(1u, std::thread::hardware_concurrency());
	nt = unsigned(std::min<size_t>(nt, std::max<size_t>(1, n / 4096)));
	if (nt <= 1)
	{
		f(size_t(0), n);
		return;
	}
	std::vector<std::thread> pool;
	const size_t chunk = (n + nt - 1) / nt;
	for (unsigned t = 0; t < nt; ++t)
	{
		const size_t a = size_t(t) * chunk, b = std::min(n, a + chunk);
		if (a < b)
			pool.emplace_back([&f, a, b]() { f(a, b); });
	}
	for (auto& th : pool)
		th.join();
}

//! nearest-valid fill (multi-source BFS, 8-connected); lab (optional) travels with the value
void fillNearest(std::vector<float>& g, int nx, int ny, std::vector<int32_t>* lab = nullptr, std::vector<int>* dist = nullptr)
{
	std::vector<int> q;
	q.reserve(g.size());
	if (dist)
		dist->assign(g.size(), 0);
	for (size_t i = 0; i < g.size(); ++i)
		if (!std::isnan(g[i]))
			q.push_back(int(i));
	if (q.empty())
	{
		std::fill(g.begin(), g.end(), 0.f);
		return;
	}
	for (size_t h = 0; h < q.size(); ++h)
	{
		const int c = q[h], cx = c % nx, cy = c / nx;
		for (int dy = -1; dy <= 1; ++dy)
			for (int dx = -1; dx <= 1; ++dx)
			{
				const int x = cx + dx, y = cy + dy;
				if (x < 0 || y < 0 || x >= nx || y >= ny)
					continue;
				const int k = y * nx + x;
				if (std::isnan(g[size_t(k)]))
				{
					g[size_t(k)] = g[size_t(c)];
					if (lab)
						(*lab)[size_t(k)] = (*lab)[size_t(c)];
					if (dist)
						(*dist)[size_t(k)] = (*dist)[size_t(c)] + 1;
					q.push_back(k);
				}
			}
	}
}

//! Gauss-Seidel relaxation of the filled cells (known == 0) towards the mean of their neighbours of the
//! same level: gaps become a smooth membrane between their borders instead of nearest-value facets
void relaxGaps(std::vector<float>& g, const std::vector<uint8_t>& known, const std::vector<int32_t>& lab, int nx, int ny, int iterations)
{
	std::vector<int> gap;
	for (size_t c = 0; c < g.size(); ++c)
		if (!known[c])
			gap.push_back(int(c));
	if (gap.empty())
		return;
	const bool useLab = !lab.empty();
	for (int it = 0; it < iterations; ++it)
	{
		// alternate the sweep direction (faster spreading)
		const bool fwd = (it & 1) == 0;
		for (size_t q = 0; q < gap.size(); ++q)
		{
			const int c = gap[fwd ? q : gap.size() - 1 - q], x = c % nx, y = c / nx;
			float s = 0;
			int m = 0;
			const int nb[4][2] = {{-1, 0}, {1, 0}, {0, -1}, {0, 1}};
			for (const auto& d : nb)
			{
				const int xx = x + d[0], yy = y + d[1];
				if (xx < 0 || yy < 0 || xx >= nx || yy >= ny)
					continue;
				const size_t k = size_t(yy) * size_t(nx) + size_t(xx);
				if (useLab && lab[k] != lab[size_t(c)])
					continue;
				s += g[k];
				++m;
			}
			if (m)
				g[size_t(c)] = s / float(m);
		}
	}
}

//! Gaussian smoothing (sigma = 1 cell) that only mixes cells of the same level (lab may be empty)
void gaussSmooth(std::vector<float>& g, const std::vector<int32_t>& lab, int nx, int ny)
{
	const float k5[5] = {0.0545f, 0.2442f, 0.4026f, 0.2442f, 0.0545f};
	std::vector<float> tmp(g.size());
	const bool useLab = !lab.empty();
	for (int pass = 0; pass < 2; ++pass)
	{
		const std::vector<float> src = pass == 0 ? g : tmp;
		std::vector<float>& dst = pass == 0 ? tmp : g;
		for (int y = 0; y < ny; ++y)
			for (int x = 0; x < nx; ++x)
			{
				const size_t k0 = size_t(y) * size_t(nx) + size_t(x);
				float s = 0, w = 0;
				for (int t = -2; t <= 2; ++t)
				{
					const int xx = pass == 0 ? std::min(nx - 1, std::max(0, x + t)) : x;
					const int yy = pass == 1 ? std::min(ny - 1, std::max(0, y + t)) : y;
					const size_t k = size_t(yy) * size_t(nx) + size_t(xx);
					if (useLab && lab[k] != lab[k0])
						continue;
					s += k5[t + 2] * src[k];
					w += k5[t + 2];
				}
				dst[k0] = w > 0 ? s / w : src[k0];
			}
	}
}

//! one robust window filter pass over the lowest surface g: a cell more than maxStep above (or
//! maxDrop below) the 20th percentile of its surroundings, relative to a local quadratic surface, is
//! removed (NaN). anchor: cells never removed as "too high". Returns the number of removed cells.
size_t windowFilter(std::vector<float>& g, std::vector<int32_t>& lab, const std::vector<uint8_t>& anchor, int nx, int ny, double cell,
                    double window, double maxStep, double maxDrop, int iterations, int threads, const std::function<bool(int)>& tick)
{
	const size_t cells = g.size();
	const int half = std::max(1, int(std::round(window / cell / 2.0)));
	// the window is sampled sparsely when it is large (the 20th percentile does not need every cell)
	const int stepW = std::max(1, half / 8);
	size_t removed = 0;
	for (int it = 0; it < iterations; ++it)
	{
		if (tick && !tick(it))
			return removed;
		std::vector<float> filled = g;
		fillNearest(filled, nx, ny);
		std::vector<float> ref(cells);
		parallelFor(size_t(ny), threads, [&](size_t y0, size_t y1) {
			std::vector<float> buf;
			for (size_t yy = y0; yy < y1; ++yy)
			{
				const int y = int(yy);
				for (int x = 0; x < nx; ++x)
				{
					// local quadratic surface through the window (terrain may slope and bend), then the
					// 20th percentile of the residuals above it: objects stick out, the terrain shape does not
					double M[6][7];
					for (auto& r : M)
						for (double& v : r)
							v = 0;
					size_t m = 0;
					const int32_t own = lab[size_t(y) * size_t(nx) + size_t(x)];
					for (int j = std::max(0, y - half); j <= std::min(ny - 1, y + half); j += stepW)
						for (int i = std::max(0, x - half); i <= std::min(nx - 1, x + half); i += stepW)
						{
							const size_t k = size_t(j) * size_t(nx) + size_t(i);
							if (own >= 0 && lab[k] != own && !std::isnan(g[k]))
								continue; // another level: not part of this cell's surroundings
							const double u = double(i - x) / half, v = double(j - y) / half, z = filled[k];
							const double b[6] = {1, u, v, u * u, u * v, v * v};
							for (int r = 0; r < 6; ++r)
							{
								for (int q = 0; q < 6; ++q)
									M[r][q] += b[r] * b[q];
								M[r][6] += b[r] * z;
							}
							++m;
						}
					double coef[6] = {0, 0, 0, 0, 0, 0};
					bool solved = m >= 12;
					// Gauss-Jordan with partial pivoting (a little ridge keeps it stable at the borders)
					for (int r = 0; r < 6 && solved; ++r)
						M[r][r] += 1e-6 * double(m);
					for (int col = 0; col < 6 && solved; ++col)
					{
						int piv = col;
						for (int r = col + 1; r < 6; ++r)
							if (std::fabs(M[r][col]) > std::fabs(M[piv][col]))
								piv = r;
						if (std::fabs(M[piv][col]) < 1e-12)
						{
							solved = false;
							break;
						}
						for (int q = 0; q < 7; ++q)
							std::swap(M[col][q], M[piv][q]);
						for (int r = 0; r < 6; ++r)
							if (r != col)
							{
								const double f = M[r][col] / M[col][col];
								for (int q = col; q < 7; ++q)
									M[r][q] -= f * M[col][q];
							}
					}
					if (solved)
						for (int r = 0; r < 6; ++r)
							coef[r] = M[r][6] / M[r][r];
					else
						coef[0] = filled[size_t(y) * size_t(nx) + size_t(x)];
					buf.clear();
					for (int j = std::max(0, y - half); j <= std::min(ny - 1, y + half); j += stepW)
						for (int i = std::max(0, x - half); i <= std::min(nx - 1, x + half); i += stepW)
						{
							const size_t k = size_t(j) * size_t(nx) + size_t(i);
							if (own >= 0 && lab[k] != own && !std::isnan(g[k]))
								continue;
							const double u = double(i - x) / half, v = double(j - y) / half;
							const double f = coef[0] + coef[1] * u + coef[2] * v + coef[3] * u * u + coef[4] * u * v + coef[5] * v * v;
							buf.push_back(float(filled[k] - f));
						}
					const size_t k = buf.size() / 5; // 20th percentile
					std::nth_element(buf.begin(), buf.begin() + long(k), buf.end());
					ref[size_t(y) * size_t(nx) + size_t(x)] = float(coef[0]) + buf[k];
				}
			}
		});
		bool changed = false;
		for (size_t c = 0; c < cells; ++c)
			if (!std::isnan(g[c]) && ((g[c] > ref[c] + float(maxStep) && !anchor[c]) || g[c] < ref[c] - float(maxDrop)))
			{
				g[c] = kNaN;
				lab[c] = -1;
				changed = true;
				++removed;
			}
		if (!changed)
			break;
	}
	return removed;
}

double median(std::vector<float>& v)
{
	if (v.empty())
		return 0;
	std::nth_element(v.begin(), v.begin() + long(v.size() / 2), v.end());
	return v[v.size() / 2];
}

} // namespace

float Raster::height(double x, double y) const
{
	double fx = (x - x0) / cell - 0.5, fy = (y - y0) / cell - 0.5;
	fx = std::min(std::max(fx, 0.0), double(nx - 1) - 1e-6);
	fy = std::min(std::max(fy, 0.0), double(ny - 1) - 1e-6);
	const int i = std::max(0, int(fx)), j = std::max(0, int(fy));
	const int i1 = std::min(i + 1, nx - 1), j1 = std::min(j + 1, ny - 1);
	const double ax = fx - i, ay = fy - j;
	auto at = [&](int a, int b) { return double(z[size_t(b) * size_t(nx) + size_t(a)]); };
	if (!level.empty())
	{
		// interpolate only between cells of the level the point lies on (no blending across a
		// retaining wall)
		const int ci = std::min(nx - 1, std::max(0, int((x - x0) / cell))), cj = std::min(ny - 1, std::max(0, int((y - y0) / cell)));
		const int32_t own = level[size_t(cj) * size_t(nx) + size_t(ci)];
		double s = 0, w = 0;
		const int ii[4] = {i, i1, i, i1}, jj[4] = {j, j, j1, j1};
		const double ww[4] = {(1 - ax) * (1 - ay), ax * (1 - ay), (1 - ax) * ay, ax * ay};
		for (int q = 0; q < 4; ++q)
			if (level[size_t(jj[q]) * size_t(nx) + size_t(ii[q])] == own)
				s += ww[q] * at(ii[q], jj[q]), w += ww[q];
		if (w > 1e-9)
			return float(s / w);
		return float(at(ci, cj));
	}
	return float(at(i, j) * (1 - ax) * (1 - ay) + at(i1, j) * ax * (1 - ay) + at(i, j1) * (1 - ax) * ay + at(i1, j1) * ax * ay);
}

Result classify(const float* xyz, size_t n, const NormalZ& normalZ, const Params& p, const External* ext, const Progress& progress)
{
	Result R;
	std::ostringstream log;
	log.setf(std::ios::fixed);
	log.precision(3);
	auto report = [&](const char* s, double f) {
		if (progress && !progress(s, f))
		{
			R.cancelled = true;
			R.error = "cancelled";
			return false;
		}
		return true;
	};
	if (!xyz || n == 0)
	{
		R.error = "empty cloud";
		return R;
	}
	const bool useN = p.useNormals && bool(normalZ);
	const float minNz = float(std::cos(std::max(0.0, std::min(89.0, p.maxSlopeDeg)) * 3.14159265358979323846 / 180.0));
	const uint8_t* ex = p.exclude;
	// a point that can be terrain at all (not excluded, not on a steep surface)
	auto usable = [&](size_t i) { return !(ex && ex[i]) && !(useN && std::fabs(normalZ(i)) < minNz); };

	// ---- grid
	float mn[2] = {std::numeric_limits<float>::max(), std::numeric_limits<float>::max()};
	float mx[2] = {-std::numeric_limits<float>::max(), -std::numeric_limits<float>::max()};
	for (size_t i = 0; i < n; ++i)
	{
		if (ex && ex[i])
		{
			++R.excludedCount;
			continue;
		}
		for (int d = 0; d < 2; ++d)
		{
			mn[d] = std::min(mn[d], xyz[3 * i + d]);
			mx[d] = std::max(mx[d], xyz[3 * i + d]);
		}
	}
	if (R.excludedCount == n)
	{
		R.error = "all points excluded";
		return R;
	}
	if (R.excludedCount)
		log << "Excluded points (noise classes): " << R.excludedCount << "\n";
	Raster& D = R.dtm;
	D.cell = std::max(0.05, p.cell);
	// keep the grid reasonable for huge extents
	while ((double(mx[0] - mn[0]) / D.cell + 1) * (double(mx[1] - mn[1]) / D.cell + 1) > 40e6)
		D.cell *= 1.5;
	if (D.cell > p.cell * 1.01)
		log << "Terrain grid enlarged to " << D.cell << " m (large extent)\n";
	D.x0 = mn[0];
	D.y0 = mn[1];
	D.nx = int(double(mx[0] - mn[0]) / D.cell) + 1;
	D.ny = int(double(mx[1] - mn[1]) / D.cell) + 1;
	const size_t cells = size_t(D.nx) * size_t(D.ny);
	auto cellOf = [&](double x, double y) -> long {
		const int i = int((x - D.x0) / D.cell), j = int((y - D.y0) / D.cell);
		if (x < D.x0 || y < D.y0 || i < 0 || j < 0 || i >= D.nx || j >= D.ny)
			return -1;
		return long(j) * D.nx + i;
	};

	// ---- robust lowest surface: second lowest point of each cell (a single noise point below the
	// terrain does not pull it down); steep and excluded points do not take part; cells with fewer
	// than 3 points stay empty
	if (!report("Terén: najnižšie body", 0.0))
		return R;
	std::vector<float> lo1(cells, std::numeric_limits<float>::max()), lo2(cells, std::numeric_limits<float>::max());
	std::vector<uint8_t> any(cells, 0);
	std::vector<uint8_t> cnt(cells, 0); // qualifying points per cell (saturating)
	for (size_t i = 0; i < n; ++i)
	{
		if (ex && ex[i])
			continue;
		const long c = cellOf(xyz[3 * i], xyz[3 * i + 1]);
		if (c < 0)
			continue;
		any[size_t(c)] = 1;
		if (useN && std::fabs(normalZ(i)) < minNz)
			continue;
		const float z = xyz[3 * i + 2];
		if (cnt[size_t(c)] < 255)
			++cnt[size_t(c)];
		float& a = lo1[size_t(c)];
		float& b = lo2[size_t(c)];
		if (z < a)
		{
			b = a;
			a = z;
		}
		else if (z < b)
			b = z;
		if ((i & 0xFFFFF) == 0 && !report("Terén: najnižšie body", 0.25 * double(i) / double(n)))
			return R;
	}
	std::vector<float> g(cells, kNaN);
	// a cell with only a couple of points (stray noise, a reflection) does not define the terrain
	for (size_t c = 0; c < cells; ++c)
		if (cnt[c] >= 3)
			g[c] = lo2[c];
	std::vector<float>().swap(lo1);
	std::vector<float>().swap(lo2);
	std::vector<uint8_t>().swap(cnt);

	// ---- levels: connected patches of the lowest surface without a step above maxStep (a retaining
	// wall, a terrace edge or the edge of a car roof separates patches; a ramp or a slope does not)
	std::vector<int32_t> lab(cells, -1);
	std::vector<size_t> patchArea;
	{
		std::vector<int> st;
		for (size_t s0 = 0; s0 < cells; ++s0)
		{
			if (std::isnan(g[s0]) || lab[s0] >= 0)
				continue;
			const int32_t id = int32_t(patchArea.size());
			size_t area = 0;
			st.assign(1, int(s0));
			lab[s0] = id;
			while (!st.empty())
			{
				const int k = st.back();
				st.pop_back();
				++area;
				const int x = k % D.nx, y = k / D.nx;
				for (int dy = -1; dy <= 1; ++dy)
					for (int dx = -1; dx <= 1; ++dx)
					{
						const int xx = x + dx, yy = y + dy;
						if ((!dx && !dy) || xx < 0 || yy < 0 || xx >= D.nx || yy >= D.ny)
							continue;
						const size_t kk = size_t(yy) * size_t(D.nx) + size_t(xx);
						if (lab[kk] >= 0 || std::isnan(g[kk]) || std::fabs(g[kk] - g[size_t(k)]) > float(p.maxStep))
							continue;
						lab[kk] = id;
						st.push_back(int(kk));
					}
			}
			patchArea.push_back(area);
		}
	}
	// cells under the scanner (it was carried 0.3 .. 3 m above the ground): walked-on terrain
	std::vector<uint8_t> anchor(cells, 0);
	{
		// which patches are terrain: walked on (under the trajectory), large, or the largest one
		const size_t np = patchArea.size();
		std::vector<uint8_t> keep(np, 0);
		size_t largest = 0;
		for (size_t i = 1; i < np; ++i)
			if (patchArea[i] > patchArea[largest])
				largest = i;
		if (np)
			keep[largest] = 1;
		const size_t minCells = size_t(std::max(1.0, p.minLevelArea / (D.cell * D.cell)));
		for (size_t i = 0; i < np; ++i)
			if (patchArea[i] >= minCells)
				keep[i] = 1;
		size_t walked = 0, anchors = 0;
		if (p.trajectory && !p.trajectory->empty())
			for (const auto& s : *p.trajectory)
			{
				const long cc = cellOf(s[0], s[1]);
				if (cc < 0)
					continue;
				const int r = std::max(1, int(std::round(0.5 / D.cell)));
				for (int dy = -r; dy <= r; ++dy)
					for (int dx = -r; dx <= r; ++dx)
					{
						const long x = cc % D.nx + dx, y = cc / D.nx + dy;
						if (x < 0 || y < 0 || x >= D.nx || y >= D.ny)
							continue;
						const size_t k = size_t(y) * size_t(D.nx) + size_t(x);
						if (lab[k] < 0)
							continue;
						const double dz = s[2] - double(g[k]);
						if (dz > 0.3 && dz < 3.0)
						{
							if (!keep[size_t(lab[k])])
							{
								keep[size_t(lab[k])] = 1;
								++walked;
							}
							if (p.trajectoryAnchors && !anchor[k])
							{
								anchor[k] = 1;
								++anchors;
							}
						}
					}
			}
		size_t kept = 0, dropped = 0;
		for (size_t k = 0; k < cells; ++k)
			if (lab[k] >= 0 && !keep[size_t(lab[k])])
			{
				g[k] = kNaN;
				lab[k] = -1;
				anchor[k] = 0;
				++dropped;
			}
		for (size_t i = 0; i < np; ++i)
			kept += keep[i];
		log << "Terrain levels: " << kept << " of " << np << " surface patches (" << walked << " found under the trajectory), " << dropped
		    << " cells of objects removed\n";
		if (anchors)
			log << "Trajectory: " << anchors << " cells walked on (anchors)\n";
	}

	// ---- window filter: cells high above (objects) or deep below (noise) their surroundings go away
	if (p.coarseWindow > p.window)
	{
		const size_t r0 = windowFilter(g, lab, anchor, D.nx, D.ny, D.cell, p.coarseWindow, std::max(p.coarseStep, p.maxStep), 1e9, 3, p.threads,
		                               [&](int it) { return report("Terén: hrubý filter", 0.25 + 0.05 * it); });
		if (R.cancelled)
			return R;
		log << "Coarse filter (" << p.coarseWindow << " m): " << r0 << " cells removed\n";
	}
	const size_t r1 = windowFilter(g, lab, anchor, D.nx, D.ny, D.cell, p.window, p.maxStep, p.maxDrop, 4, p.threads,
	                               [&](int it) { return report("Terén: filter", 0.4 + 0.05 * it); });
	if (R.cancelled)
		return R;
	log << "Window filter (" << p.window << " m): " << r1 << " cells removed\n";
	D.mask.assign(cells, 0);
	size_t observed = 0;
	for (size_t c = 0; c < cells; ++c)
	{
		D.mask[c] = !std::isnan(g[c]) ? 2 : (any[c] ? 1 : 0);
		observed += D.mask[c] == 2;
	}
	if (observed < 4)
	{
		R.error = "no terrain found";
		return R;
	}
	// fill the gaps from the nearest terrain (the level travels with the value), relax them into a
	// smooth surface and smooth within each level only, so the step at a retaining wall stays sharp
	{
		std::vector<uint8_t> known(cells);
		for (size_t c = 0; c < cells; ++c)
			known[c] = !std::isnan(g[c]);
		fillNearest(g, D.nx, D.ny, &lab);
		relaxGaps(g, known, lab, D.nx, D.ny, 150);
	}
	gaussSmooth(g, lab, D.nx, D.ny);
	D.z = g;
	D.level = lab;
	std::vector<float>().swap(g);

	// ---- refinement: from the lowest points to the mean ground surface of every cell. Ground
	// candidates are the usable points in a band around the model; the mean offset per cell moves the
	// cell, cells without candidates take the offset of the nearest measured cell of their level.
	if (p.refineIterations > 0)
	{
		std::vector<float> shifts;
		for (int it = 0; it < p.refineIterations; ++it)
		{
			if (!report("Terén: spresnenie", 0.62 + 0.06 * it))
				return R;
			const bool last = it == p.refineIterations - 1;
			const float lo = -float(it == 0 ? std::max(p.below, p.tolerance) : p.tolerance);
			const float hi = float(last ? std::min(p.tolerance, p.refineUpper) : p.tolerance);
			std::vector<double> sum(cells, 0.0);
			std::vector<uint32_t> num(cells, 0);
			// per-thread partial sums when they fit in memory, else one thread
			unsigned nt = p.threads > 0 ? unsigned(p.threads) : std::max(1u, std::thread::hardware_concurrency());
			nt = unsigned(std::max<size_t>(1, std::min<size_t>(nt, size_t(64e6) / std::max<size_t>(1, cells))));
			nt = unsigned(std::min<size_t>(nt, std::max<size_t>(1, n / 65536)));
			std::vector<std::vector<float>> tsum(nt);
			std::vector<std::vector<uint32_t>> tnum(nt);
			auto accumulate = [&](unsigned t, size_t a, size_t b) {
				std::vector<float>& S = tsum[t];
				std::vector<uint32_t>& M = tnum[t];
				for (size_t i = a; i < b; ++i)
				{
					if (!usable(i))
						continue;
					const long c = cellOf(xyz[3 * i], xyz[3 * i + 1]);
					if (c < 0 || D.mask[size_t(c)] != 2)
						continue;
					const float h = xyz[3 * i + 2] - D.height(xyz[3 * i], xyz[3 * i + 1]);
					if (h < lo || h > hi)
						continue;
					S[size_t(c)] += h;
					M[size_t(c)]++;
				}
			};
			for (unsigned t = 0; t < nt; ++t)
			{
				tsum[t].assign(cells, 0.f);
				tnum[t].assign(cells, 0);
			}
			{
				std::vector<std::thread> pool;
				const size_t chunk = (n + nt - 1) / nt;
				for (unsigned t = 1; t < nt; ++t)
				{
					const size_t a = size_t(t) * chunk, b = std::min(n, a + chunk);
					if (a < b)
						pool.emplace_back([&accumulate, t, a, b]() { accumulate(t, a, b); });
				}
				accumulate(0, 0, std::min(n, chunk));
				for (auto& th : pool)
					th.join();
			}
			for (unsigned t = 0; t < nt; ++t)
			{
				for (size_t c = 0; c < cells; ++c)
				{
					sum[c] += tsum[t][c];
					num[c] += tnum[t][c];
				}
				std::vector<float>().swap(tsum[t]);
				std::vector<uint32_t>().swap(tnum[t]);
			}
			std::vector<float> corr(cells, kNaN);
			std::vector<int32_t> clab = D.level;
			for (size_t c = 0; c < cells; ++c)
				if (num[c] >= 3)
					corr[c] = float(sum[c] / num[c]);
			fillNearest(corr, D.nx, D.ny, &clab);
			// the filled offset is taken only from the own level (another level keeps 0)
			for (size_t c = 0; c < cells; ++c)
			{
				if (clab[c] != D.level[c])
					corr[c] = 0.f;
				D.z[c] += corr[c];
				if (last && num[c] >= 3)
					shifts.push_back(corr[c]);
			}
			if (last)
				for (size_t c = 0; c < cells; ++c)
					if (D.mask[c] == 2 && num[c] < 3)
						D.mask[c] = 1; // no ground points close to the model after all
		}
		R.refineShift = median(shifts);
		log << "Refinement: median shift of the last iteration " << R.refineShift << " m\n";
	}
	observed = 0;
	for (size_t c = 0; c < cells; ++c)
		observed += D.mask[c] == 2;
	log << "Terrain model: " << D.nx << " x " << D.ny << " cells of " << D.cell << " m, terrain seen in " << observed << " cells\n";

	// ---- external terrain (e.g. airborne lidar ground): fills the cells where the SLAM cloud does
	// not see the terrain (with a smooth transition), or replaces the SLAM terrain (replace)
	if (ext && ext->xyz && ext->n > 0)
	{
		if (!report("Terén: externý terén", 0.78))
			return R;
		std::vector<double> sum(cells, 0.0);
		std::vector<uint32_t> num(cells, 0);
		for (size_t i = 0; i < ext->n; ++i)
		{
			const long c = cellOf(ext->xyz[3 * i], ext->xyz[3 * i + 1]);
			if (c < 0)
				continue;
			sum[size_t(c)] += ext->xyz[3 * i + 2];
			num[size_t(c)]++;
		}
		std::vector<float> e(cells, kNaN);
		size_t used = 0;
		for (size_t c = 0; c < cells; ++c)
			if (num[c])
			{
				e[c] = float(sum[c] / num[c]);
				++used;
			}
		if (used < 10)
			log << "External terrain: only " << used << " cells covered - terrain from the SLAM cloud kept\n";
		else
		{
			double offset = 0;
			// the external ground is sparse: compare it with the SLAM model at its own cells
			std::vector<float> d;
			for (size_t c = 0; c < cells; ++c)
				if (num[c] && D.mask[c] == 2)
					d.push_back(D.z[c] - e[c]);
			const size_t common = d.size();
			if (common >= 10)
			{
				const double off = median(d);
				log << "External terrain: height offset SLAM - external " << off << " m (" << common << " cells)"
				    << (ext->alignHeight ? ", corrected" : ", NOT corrected") << "\n";
				if (std::fabs(off) > 0.3)
					log << "WARNING: large height offset - check the height systems of both clouds\n";
				if (ext->alignHeight)
					offset = off;
			}
			else
				log << "External terrain: too few common cells to estimate the height offset\n";
			// sparse points: a smooth membrane between them (not nearest-value facets)
			std::vector<float> m(cells, kNaN);
			std::vector<uint8_t> known(cells, 0);
			for (size_t c = 0; c < cells; ++c)
				if (num[c])
				{
					m[c] = e[c] + float(offset);
					known[c] = 1;
				}
			fillNearest(m, D.nx, D.ny);
			std::vector<int32_t> none;
			relaxGaps(m, known, none, D.nx, D.ny, 100);
			gaussSmooth(m, none, D.nx, D.ny);
			// cells to take from the external model: covered by it (within ~2 cells) and, unless
			// replacing, not seen by the SLAM cloud; a transition of 2 cells blends both
			std::vector<float> wgt(cells, 0.f);
			const int B = 2;
			std::vector<float> seen(cells, kNaN);
			for (size_t c = 0; c < cells; ++c)
				if (D.mask[c] == 2)
					seen[c] = 0.f;
			std::vector<int> distSeen;
			if (!ext->replace)
				fillNearest(seen, D.nx, D.ny, nullptr, &distSeen);
			size_t taken = 0;
			for (int y = 0; y < D.ny; ++y)
				for (int x = 0; x < D.nx; ++x)
				{
					const size_t c = size_t(y) * size_t(D.nx) + size_t(x);
					bool near = false;
					for (int j = std::max(0, y - 2); j <= std::min(D.ny - 1, y + 2) && !near; ++j)
						for (int i = std::max(0, x - 2); i <= std::min(D.nx - 1, x + 2) && !near; ++i)
							near = num[size_t(j) * size_t(D.nx) + size_t(i)] > 0;
					if (!near)
						continue;
					float w = 1.f;
					if (!ext->replace)
						w = observed ? std::min(1.f, float(distSeen[c]) / float(B + 1)) : 1.f;
					if (w > 0)
					{
						D.z[c] = (1 - w) * D.z[c] + w * m[c];
						++taken;
					}
				}
			R.externalUsed = true;
			R.externalOffset = offset;
			log << "External terrain: " << used << " cells with points, model taken in " << taken << " cells (" << (ext->replace ? "replace" : "gaps")
			    << ")\n";
		}
	}

	// ---- classification
	if (!report("Terén: klasifikácia", 0.85))
		return R;
	try
	{
		R.ground.assign(n, 0);
		R.hag.assign(n, 0.f);
	}
	catch (const std::bad_alloc&)
	{
		R.error = "not enough memory";
		return R;
	}
	// cells at the border of two levels (retaining walls, terrace edges): a cell holds the lowest
	// level, so the points of the upper level in it are tested against that level too
	std::vector<uint8_t> border(cells, 0);
	if (!D.level.empty())
		for (int y = 0; y < D.ny; ++y)
			for (int x = 0; x < D.nx; ++x)
			{
				const size_t c = size_t(y) * size_t(D.nx) + size_t(x);
				for (int dy = -1; dy <= 1 && !border[c]; ++dy)
					for (int dx = -1; dx <= 1; ++dx)
					{
						const int xx = x + dx, yy = y + dy;
						if (xx >= 0 && yy >= 0 && xx < D.nx && yy < D.ny && D.level[size_t(yy) * size_t(D.nx) + size_t(xx)] != D.level[c])
						{
							border[c] = 1;
							break;
						}
					}
			}
	// height of the point above level L: plane through the cells of L around the point
	auto heightOnLevel = [&](double px, double py, int ci, int cj, int32_t L) -> double {
		double S[3][4] = {{0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}};
		int m = 0;
		for (int j = std::max(0, cj - 2); j <= std::min(D.ny - 1, cj + 2); ++j)
			for (int i = std::max(0, ci - 2); i <= std::min(D.nx - 1, ci + 2); ++i)
			{
				const size_t k = size_t(j) * size_t(D.nx) + size_t(i);
				if (D.level[k] != L)
					continue;
				const double u = (D.x0 + (i + 0.5) * D.cell - px) / D.cell, v = (D.y0 + (j + 0.5) * D.cell - py) / D.cell, z = D.z[k];
				const double b[3] = {1, u, v};
				for (int r = 0; r < 3; ++r)
				{
					for (int q = 0; q < 3; ++q)
						S[r][q] += b[r] * b[q];
					S[r][3] += b[r] * z;
				}
				++m;
			}
		if (m == 0)
			return std::numeric_limits<double>::quiet_NaN();
		if (m < 4)
			return S[0][3] / S[0][0]; // mean
		// 3 x 3 solve (Cramer); the value at the point is the constant term
		auto det3 = [](double a[3][3]) {
			return a[0][0] * (a[1][1] * a[2][2] - a[1][2] * a[2][1]) - a[0][1] * (a[1][0] * a[2][2] - a[1][2] * a[2][0]) +
			       a[0][2] * (a[1][0] * a[2][1] - a[1][1] * a[2][0]);
		};
		double A[3][3], B[3][3];
		for (int r = 0; r < 3; ++r)
			for (int q = 0; q < 3; ++q)
				A[r][q] = B[r][q] = S[r][q];
		const double d = det3(A);
		if (std::fabs(d) < 1e-9)
			return S[0][3] / S[0][0];
		for (int r = 0; r < 3; ++r)
			B[r][0] = S[r][3];
		return det3(B) / d;
	};
	std::atomic<size_t> groundCount{0}, borderGround{0};
	parallelFor(n, p.threads, [&](size_t a, size_t b) {
		size_t local = 0, localB = 0;
		for (size_t i = a; i < b; ++i)
		{
			const double px = xyz[3 * i], py = xyz[3 * i + 1];
			float h = xyz[3 * i + 2] - D.height(px, py);
			bool g = h <= float(p.tolerance) && h >= -float(p.below);
			if (!g && !border.empty())
			{
				const int ci = std::min(D.nx - 1, std::max(0, int((px - D.x0) / D.cell))), cj = std::min(D.ny - 1, std::max(0, int((py - D.y0) / D.cell)));
				const size_t c = size_t(cj) * size_t(D.nx) + size_t(ci);
				if (border[c])
				{
					int32_t tried[9];
					int nt = 0;
					for (int dy = -1; dy <= 1 && !g; ++dy)
						for (int dx = -1; dx <= 1 && !g; ++dx)
						{
							const int xx = ci + dx, yy = cj + dy;
							if (xx < 0 || yy < 0 || xx >= D.nx || yy >= D.ny)
								continue;
							const int32_t L = D.level[size_t(yy) * size_t(D.nx) + size_t(xx)];
							if (L == D.level[c] || std::find(tried, tried + nt, L) != tried + nt)
								continue;
							tried[nt++] = L;
							const double z = heightOnLevel(px, py, ci, cj, L);
							if (std::isnan(z))
								continue;
							const float h2 = float(xyz[3 * i + 2] - z);
							if (h2 <= float(p.tolerance) && h2 >= -float(p.below))
							{
								h = h2;
								g = true;
								++localB;
							}
						}
				}
			}
			R.hag[i] = h;
			if (g && usable(i))
			{
				R.ground[i] = 1;
				++local;
			}
		}
		groundCount += local;
		borderGround += localB;
	});
	if (borderGround)
		log << "Terrain points at level borders (other level): " << borderGround << "\n";
	R.groundCount = groundCount;
	log << "Terrain points: " << R.groundCount << " of " << n << "\n";
	report("Terén: hotovo", 1.0);
	R.log = log.str();
	R.ok = true;
	return R;
}

Raster modelFromGround(const float* xyz, size_t n, const uint8_t* isGround, double cell, double maxGap)
{
	Raster D;
	if (!xyz || !isGround || n == 0)
		return D;
	double mn[2] = {1e300, 1e300}, mx[2] = {-1e300, -1e300};
	size_t ng = 0;
	for (size_t i = 0; i < n; ++i)
		if (isGround[i])
		{
			++ng;
			for (int d = 0; d < 2; ++d)
			{
				mn[d] = std::min(mn[d], double(xyz[3 * i + d]));
				mx[d] = std::max(mx[d], double(xyz[3 * i + d]));
			}
		}
	if (ng < 3)
		return D;
	D.cell = std::max(0.02, cell);
	while (((mx[0] - mn[0]) / D.cell + 1) * ((mx[1] - mn[1]) / D.cell + 1) > 40e6)
		D.cell *= 1.5;
	D.x0 = mn[0];
	D.y0 = mn[1];
	D.nx = int((mx[0] - mn[0]) / D.cell) + 1;
	D.ny = int((mx[1] - mn[1]) / D.cell) + 1;
	const size_t cells = size_t(D.nx) * size_t(D.ny);
	std::vector<double> sum(cells, 0.0);
	std::vector<uint32_t> num(cells, 0);
	for (size_t i = 0; i < n; ++i)
		if (isGround[i])
		{
			const int ci = std::min(D.nx - 1, int((xyz[3 * i] - D.x0) / D.cell)), cj = std::min(D.ny - 1, int((xyz[3 * i + 1] - D.y0) / D.cell));
			const size_t c = size_t(cj) * size_t(D.nx) + size_t(ci);
			sum[c] += xyz[3 * i + 2];
			num[c]++;
		}
	std::vector<float> g(cells, kNaN);
	std::vector<uint8_t> known(cells, 0);
	for (size_t c = 0; c < cells; ++c)
		if (num[c])
		{
			g[c] = float(sum[c] / num[c]);
			known[c] = 1;
		}
	std::vector<int> dist;
	fillNearest(g, D.nx, D.ny, nullptr, &dist);
	std::vector<int32_t> none;
	relaxGaps(g, known, none, D.nx, D.ny, 300);
	// measured cells keep their mean (many points: already smooth), the filled ones are smoothed
	std::vector<float> sm = g;
	gaussSmooth(sm, none, D.nx, D.ny);
	for (size_t c = 0; c < cells; ++c)
		if (num[c] < 3)
			g[c] = sm[c];
	D.z = std::move(g);
	D.mask.assign(cells, 0);
	const int maxCells = int(std::ceil(maxGap / D.cell));
	for (size_t c = 0; c < cells; ++c)
		D.mask[c] = num[c] ? 2 : (dist[c] <= maxCells ? 1 : 0);
	return D;
}

} // namespace groundcore
