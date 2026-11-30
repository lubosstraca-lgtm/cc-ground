#pragma once
// Ground (terrain) classification of SLAM point clouds.
//
// Lowest-surface grid + robust window filter (as in the TreeSeg and SLAM Normals plugins), plus:
//  - normals: points of steep surfaces (walls, curb faces, the foot of a facade) are never terrain,
//  - levels: separate terrain surfaces (terraces, yards behind retaining walls) are kept when large
//    enough or walked on, raised patches (cars, kiosks, plinths) are dropped,
//  - trajectory: cells the scanner was carried over are terrain anchors (never removed as objects),
//  - excluded points (e.g. noise classes 7 / 18 from the ghost filter) take no part,
//  - coarse pass with a large window for large objects without a sharp edge (dense shrubs),
//  - refinement: the model is moved from the lowest points to the mean ground surface per cell,
//    so slopes, curbs and rough ground are followed within the noise of the scanner.
//
// Pure C++17 (no CloudCompare / Qt). Same API as GroundCore in cc-normals (superset).

#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace groundcore
{

struct Params
{
	double cell = 0.25;        //!< (m) terrain model grid
	double window = 6.0;       //!< (m) window of the robust filter (objects smaller than about half of it are removed)
	double maxStep = 0.30;     //!< (m) a cell higher than this above its surroundings is not terrain (cars, benches, plinths)
	double maxDrop = 1.00;     //!< (m) a cell lower than this below its surroundings is noise (reflections, ghosts)
	double tolerance = 0.08;   //!< (m) points up to this above the terrain model are terrain
	double below = 0.20;       //!< (m) ... and down to this below it
	double maxSlopeDeg = 40.0; //!< steeper surfaces (by the normal) are not terrain
	bool useNormals = true;
	int threads = 0;
	//! levels: a separate terrain surface (terrace, yard behind a retaining wall) is terrain when it
	//! is at least this large (m^2), or when the scanner was carried over it
	double minLevelArea = 25.0;
	//! scanner positions (trajectory, local coordinates of the cloud); optional
	const std::vector<std::array<double, 3>>* trajectory = nullptr;

	// ---- additions of the standalone plugin (defaults keep the behaviour of cc-normals except refinement)
	//! per point: non-zero = the point takes no part (noise classes, ...); optional
	const uint8_t* exclude = nullptr;
	//! (m) coarse pass with this window before the normal one (0 = off): large objects without a sharp
	//! edge (dense shrubs, piles) are removed; the threshold of the coarse pass is coarseStep
	double coarseWindow = 0.0;
	double coarseStep = 0.6;
	//! cells under the trajectory (scanner 0.3 .. 3 m above them) are never removed as objects
	bool trajectoryAnchors = true;
	//! refinement of the model to the mean ground surface (iterations, 0 = off)
	int refineIterations = 2;
	//! (m) upper clip of the ground band in the last refinement iteration (grass, leaf litter on top)
	double refineUpper = 0.05;
};

//! terrain from another source (e.g. classified airborne lidar), same coordinates as the cloud
struct External
{
	const float* xyz = nullptr; //!< n x 3
	size_t n = 0;
	bool alignHeight = true;    //!< estimate and remove the vertical offset to the SLAM terrain
	bool replace = false;       //!< true: replaces the SLAM terrain wherever it has data; false: only fills
	                            //!< the places where the SLAM cloud does not see the terrain
};

struct Raster
{
	double x0 = 0, y0 = 0, cell = 1; //!< cell (i,j) centre = (x0 + (i+0.5)*cell, y0 + (j+0.5)*cell)
	int nx = 0, ny = 0;
	std::vector<float> z;
	std::vector<uint8_t> mask;       //!< 0 = no data, 1 = inside the data, 2 = terrain observed
	std::vector<int32_t> level;      //!< terrain level (connected surface) of every cell
	float height(double x, double y) const; //!< bilinear (within the level of the point)
	bool valid() const { return nx > 0 && ny > 0; }
};

struct Result
{
	bool ok = false;
	bool cancelled = false;
	std::string error;
	std::string log;
	std::vector<uint8_t> ground; //!< per point: 1 = terrain
	std::vector<float> hag;      //!< per point: height above the terrain model (m)
	Raster dtm;
	size_t groundCount = 0;
	bool externalUsed = false;
	double externalOffset = 0;   //!< (m) added to the external terrain (SLAM - external)
	size_t excludedCount = 0;    //!< points left out (Params::exclude)
	double refineShift = 0;      //!< (m) median shift of the model by the refinement
};

//! progress(stage, fraction 0..1) -> false to cancel
using Progress = std::function<bool(const char*, double)>;

//! z component of the normal of point i (empty function: the cloud has no normals)
using NormalZ = std::function<float(size_t)>;

//! xyz: n x 3 floats
Result classify(const float* xyz, size_t n, const NormalZ& normalZ, const Params& p, const External* ext = nullptr,
                const Progress& progress = {});

//! terrain model from points that are already classified (isGround[i] != 0), e.g. after manual
//! edits: mean of the ground points per cell, gaps up to maxGap (m) filled, light smoothing.
//! Cells farther than maxGap from measured terrain have mask 0.
Raster modelFromGround(const float* xyz, size_t n, const uint8_t* isGround, double cell, double maxGap = 2.0);

} // namespace groundcore
