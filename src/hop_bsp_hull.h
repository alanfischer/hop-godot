#pragma once

#include <hop/fixed16.h>
#include <cmath>
#include <cstdint>
#include <type_traits>

#include "hop_bsp_format.h"

// The GoldSrc hull trace itself, on its own: the point descent, Quake's recursive hull
// check with the mover's box expanding the planes, the sweeps built on it and the
// push-out search. hop_bsp_traceable.h wraps it in a hop::traceable; this file needs
// nothing from hop but its scalars, so a target with no room for the rest (the GBA port)
// can trace the same trees with the same code.
//
// Every type and function is templated on the scalar S: double, which is what the
// traceable uses, or hop::fixed16. What differs between them is gathered in hull_math<S>.
//
// The double instantiation is the original code, expression for expression: operands are
// grouped as they were and nothing is reassociated, so it gives bit-identical results.
//
// fixed16 differs in its planes. A float normal rounded to Q16.16 is off by up to 2^-17 a
// component, which moves a sloped plane ~0.01 units 1,500 units out from the origin --
// enough to flip a start that sat just outside DIST_EPSILON. So a fixed16 plane keeps its
// normal in Q2.30 (fixed_plane), and the two products a normal enters -- the plane
// distance n.p and a box's support |n|.half -- are summed at 64 bits and rounded once. A
// normal copied out (a hit or exit normal) is rounded to Q16.16. Distances otherwise run
// in Q16.16 throughout, so a fixed16 trace needs its coordinates under 32,768 units, which
// GoldSrc's +-4,096 world is well inside.

// Which axis is up: 2, GoldSrc's z, unless HOPBSP_UP says 1, for a map whose converter turned it
// into Godot's axes (x, y, z = GoldSrc's -x, z, y). The walk itself treats all three alike; what
// knows up from across is the hulls' boxes, the heightfield, and hull_push_out's `prefer`. A
// plane of type 0 to 2 must face along plus that axis: a converter that turns x round flips it, swapping its
// nodes' children. The same in every file of a program.
#ifndef HOPBSP_UP
#define HOPBSP_UP 2
#endif

namespace hopbsp {

inline constexpr int up_axis = HOPBSP_UP;
inline constexpr int across_axis = 3 - up_axis; // the level axis that isn't x
static_assert(up_axis == 1 || up_axis == 2, "up is y or z");

// Trace crosspoints are placed this far on the near side of the plane, so a
// trace that stops on a surface never ends up microscopically inside it. Quake's
// DIST_EPSILON, in GoldSrc units.
inline constexpr double DIST_EPSILON = 0.03125;

// Slop band on the "is this mover stuck?" test, in GoldSrc units. Contents is a
// strict d < 0, so a point exactly ON a plane is outside it — but a mover RESTING on
// a floor is exactly that point, and nothing survives the trip through a rotated
// entity's transform exactly. A standing player traces as the point at feet+36, which
// is precisely the floor's expanded top plane, so a hair of float error puts them
// microscopically inside the floor they are standing on, everywhere, all the time.
//
// On open floor that costs nothing: the escape is straight up with ~zero depth. It
// turns vicious next to a wall, because the wall blocks the upward candidate AND every
// sideways candidate is measured at the same height, so each one lands a hair inside
// the same floor and is rejected too. The only candidate left is the one that leaves
// the model altogether — which is how a rider standing in the back corner of
// ww_golem's cockpit got fired out sideways through its hull.
//
// Half of DIST_EPSILON, the epsilon the traces already keep their endpoints off
// surfaces by, so a point this trace could legitimately produce is never called stuck.
inline constexpr double STUCK_SLOP = DIST_EPSILON * 0.5;

// How close to parallel an axis must be to the contact surface before its end stops
// being decidable — see box_support_point. A cosine, so this is an angle: 0.08 is
// about 4.5 degrees of tilt.
inline constexpr double CONTACT_TIE_BAND = 0.08;

// Engine-baked hull box sizes (Half-Life). These live in the engine, not the
// file: the compiler expanded the clipnode trees for exactly these boxes, so a
// consumer has to know them to pick a hull and offset the traced point. In the file's axes, z up.
struct hull_size {
	double mins[3];
	double maxs[3];
};
inline constexpr hull_size HULL_SIZES[4] = {
	{ {   0,   0,   0 }, {  0,  0,  0 } },  // 0 — point hull
	{ { -16, -16, -36 }, { 16, 16, 36 } },  // 1 — standing player (32x32x72)
	{ { -32, -32, -32 }, { 32, 32, 32 } },  // 2 — large monster (64x64x64)
	{ { -16, -16, -18 }, { 16, 16, 18 } },  // 3 — crouched player (32x32x36)
};

// GoldSrc's SV_HullForEntity sizing rule, on a mover's GoldSrc-space box size.
//
// One deviation, at the bottom end. GoldSrc's rule is `sx <= 8 -> hull 0`, which works
// there only because entities are built to fit the hulls: a projectile is SetSize(0,0,0)
// and a player is exactly 32 wide, so nothing lands in between. A host engine's bodies
// are sized by whatever the art wanted, and anything between 8 and 32 units wide used to
// be handed hull 3 — a 32x32x36 box, several times its size, expanded around a corner
// rather than its centre. A 12-unit satchel stopped 6 units short of one face of a wall
// and 26 short of the other.
//
// A sized hull is only the right answer for a mover that actually matches it, so below
// 32 units the trace uses hull 0 and inflates it by the mover's own radius instead (see
// trace_solid). That is what GoldSrc does with projectiles, and it is exact rather than
// approximate. Players and monsters are unaffected: 32 wide still picks 1 or 3 by
// height, over 36 still picks 2.
//
// It is not purely a fidelity improvement — hull 0 is the only hull without CLIP
// brushes in it, so a body that moves down here stops being blocked by clip geometry.
// For projectiles that is correct and is what GoldSrc does. A small body that DOES want
// clip brushes has to be sized to a hull, same as in Half-Life.
inline int hull_for_size(double sx, double sz) {
	if (sx < 32.0) return 0;
	if (sx <= 36.0) return (sz <= 36.0) ? 3 : 1;
	return 2;
}

// The tree records, as hop_bsp lays them out but aligned. hop_bsp packs its records, since
// they come out of whatever file was loaded, and a packed field has alignment 1: a CPU
// without unaligned loads -- every target that wants fixed16 -- reads it a byte at a time,
// which on the GBA tripled the cost of the descent. Every field of these records is whole
// words or sits at its natural offset, so the layout is the same and only the promise
// differs: trees read through these must be 4-byte aligned.
struct aligned_node {
	int32_t planenum;
	int16_t children[2];
	int16_t mins[3], maxs[3];
	uint16_t firstface;
	uint16_t numfaces;
};
struct aligned_clipnode {
	int32_t planenum;
	int16_t children[2];
};
struct aligned_leaf {
	int32_t contents;
	int32_t visofs;
	int16_t mins[3], maxs[3];
	uint16_t firstmarksurface;
	uint16_t nummarksurfaces;
	uint8_t ambient_level[4];
};
static_assert(sizeof(aligned_node) == sizeof(hop_bsp::BSPNode) &&
              sizeof(aligned_clipnode) == sizeof(hop_bsp::BSPClipNode) &&
              sizeof(aligned_leaf) == sizeof(hop_bsp::BSPLeaf),
              "the aligned records must lay out as the packed ones do");

// A fixed16 plane: hop_bsp::BSPPlane's layout, with the normal in Q2.30 and the
// distance in Q16.16. See the top of this file for why the normal is not Q16.16.
struct fixed_plane {
	int32_t normal[3];
	hop::fixed16 dist;
	int32_t type;
};

inline constexpr int32_t round_raw(double x, int bits) {
	const double s = x * static_cast<double>(int64_t(1) << bits);
	return static_cast<int32_t>(s < 0 ? s - 0.5 : s + 0.5);
}

// A file plane in fixed16, rounded to nearest.
inline fixed_plane to_fixed(const hop_bsp::BSPPlane &pl) {
	fixed_plane f;
	for (int i = 0; i < 3; ++i) f.normal[i] = round_raw(pl.normal[i], 30);
	f.dist = hop::fixed16::from_raw(round_raw(pl.dist, 16));
	f.type = pl.type;
	return f;
}

// Everything the trace does with a scalar beyond + - * / and comparison.
//
//   plane     the plane record the hull's `planes` points at
//   node, clipnode, leaf
//             the tree records: hop_bsp's own for double, aligned twins for fixed16
//   lit(x)    a constant of this file, which are all written as double
//   huge()    larger than any distance a trace produces
//   n(c)      one component of a plane normal, as a scalar
//   dot       a plane's n.p, without the distance
//   support   |n|.half: how far half-extents reach along n, unturned
//   dot_col   n . column j of a basis
//   length    |v|
//   past(l)   how far short of a plane a trace of length l can stop through rounding alone
template <typename S> struct hull_math;

template <> struct hull_math<double> {
	using plane = hop_bsp::BSPPlane;
	using node = hop_bsp::BSPNode;
	using clipnode = hop_bsp::BSPClipNode;
	using leaf = hop_bsp::BSPLeaf;
	static constexpr double lit(double x) { return x; }
	static constexpr double huge() { return 1e30; }
	static double n(double c) { return c; }
	static double dot(const plane &pl, const double p[3]) {
		return pl.normal[0] * p[0] + pl.normal[1] * p[1] + pl.normal[2] * p[2];
	}
	template <typename N> static double support(const N n[3], const double half[3]) {
		const double nx = n[0] < 0 ? -(double)n[0] : (double)n[0];
		const double ny = n[1] < 0 ? -(double)n[1] : (double)n[1];
		const double nz = n[2] < 0 ? -(double)n[2] : (double)n[2];
		return nx * half[0] + ny * half[1] + nz * half[2];
	}
	template <typename N> static double dot_col(const N n[3], const double a[3][3], int j) {
		return (double)n[0] * a[0][j] + (double)n[1] * a[1][j] + (double)n[2] * a[2][j];
	}
	static double length(const double v[3]) {
		double len2 = 0;
		for (int i = 0; i < 3; ++i) len2 += v[i] * v[i];
		return std::sqrt(len2);
	}
	static constexpr double past(double) { return 0.0; }
};

template <> struct hull_math<hop::fixed16> {
	using S = hop::fixed16;
	using plane = fixed_plane;
	using node = aligned_node;
	using clipnode = aligned_clipnode;
	using leaf = aligned_leaf;
	static constexpr S lit(double x) { return S::from_raw(round_raw(x, 16)); }
	static constexpr S huge() { return S::from_raw(INT32_MAX); }
	// A Q2.30 normal component rounded to Q16.16. Its magnitude is at most 2^30, so adding
	// the half step stays inside 32 bits.
	static S n(int32_t c) { return S::from_raw((c + (1 << 13)) >> 14); }
	static S dot(const plane &pl, const S p[3]) { return fused(pl.normal, p[0], p[1], p[2], false); }
	template <typename N> static S support(const N n[3], const S half[3]) {
		return fused(n, half[0], half[1], half[2], true);
	}
	template <typename N> static S dot_col(const N n[3], const S a[3][3], int j) {
		return fused(n, a[0][j], a[1][j], a[2][j], false);
	}
	// Squared at 64 bits: a Q16.16 square overflows past 181 units.
	static S length(const S v[3]) {
		uint64_t len2 = 0;
		for (int i = 0; i < 3; ++i) len2 += static_cast<uint64_t>(static_cast<int64_t>(v[i].raw) * v[i].raw);
		// floor(sqrt) of a Q32.32 is the Q16.16 root, a bit pair at a time.
		uint64_t root = 0, bit = uint64_t(1) << 62;
		while (bit > len2) bit >>= 2;
		while (bit != 0) {
			if (len2 >= root + bit) {
				len2 -= root + bit;
				root = (root >> 1) + bit;
			} else {
				root >>= 1;
			}
			bit >>= 2;
		}
		return S::from_raw(root > INT32_MAX ? INT32_MAX : static_cast<int32_t>(root));
	}
	// A crosspoint is l times a Q16.16 fraction, and every product on the way to it rounds
	// down: one fraction step of l, and a step for each of the three roundings after it.
	static S past(S l) { return S::from_raw((l.raw >> 16) + 3); }

private:
	// n.(x, y, z), or |n|.(x, y, z) with `absolute`, summed at 64 bits and rounded down
	// once. n is a plane's Q2.30 normal, or a Q16.16 direction.
	static int64_t raw(int32_t c) { return c; }
	static int64_t raw(S c) { return c.raw; }
	template <typename N> static S fused(const N n[3], S x, S y, S z, bool absolute) {
		constexpr int shift = std::is_same_v<N, S> ? 16 : 30;
		int64_t c[3] = { raw(n[0]), raw(n[1]), raw(n[2]) };
		if (absolute)
			for (int64_t &k : c) k = k < 0 ? -k : k;
		return S::from_raw(static_cast<int32_t>((c[0] * x.raw + c[1] * y.raw + c[2] * z.raw) >> shift));
	}
};

// Scalar parameters are read from the hull (or basis) a call is about, never deduced from
// themselves, so a double literal still passes where S is fixed16 and nullptr where a
// pointer is optional.
template <typename S> struct same { using type = S; };
template <typename S> using same_t = typename same<S>::type;

// One hull's tree. hull 0 descends `nodes` and reads contents out of `leafs`;
// hulls 1..3 descend `clipnodes`, whose negative children ARE the contents.
// Both are addressed through child_in(), so the trace is written once.
template <typename S>
struct hull {
	const typename hull_math<S>::plane *planes = nullptr;
	const typename hull_math<S>::node *nodes = nullptr;
	const typename hull_math<S>::leaf *leafs = nullptr;
	const typename hull_math<S>::clipnode *clipnodes = nullptr;
	int node_count = 0;   // entries in whichever tree array is live
	int leaf_count = 0;
	int root = 0;

	bool valid() const { return planes != nullptr && (nodes != nullptr || clipnodes != nullptr); }

	// Node `num`'s plane, and its child `side`: >= 0 is another node, < 0 a contents value.
	// The tree's format (Clip: clipnodes, or else nodes and leafs) is a template argument:
	// each walk asks once which it is and then descends with these. Asking at every node
	// was a fourteenth of a trace on the GBA, where ARM code runs from ROM at ~5 cycles an
	// instruction.
	template <bool Clip> int planenum_in(int num) const {
		if constexpr (Clip) return clipnodes[num].planenum;
		else return nodes[num].planenum;
	}
	template <bool Clip> int child_in(int num, int side) const {
		if constexpr (Clip) {
			return clipnodes[num].children[side];
		} else {
			int c = nodes[num].children[side];
			if (c >= 0) return c;
			int leaf = -1 - c;
			if (leaf < 0 || leaf >= leaf_count) return hop_bsp::CONTENTS_SOLID;
			return (int)leafs[leaf].contents;
		}
	}
};

// Hull `i` (0..3) of model `model` of a parsed BSP, in double, over the file's own records:
// hull 0 is nodes and leafs, hulls 1..3 are clipnodes.
inline hull<double> hull_from_view(const hop_bsp::BlobView &v, int model, int i) {
	hull<double> h;
	h.planes = v.planes;
	h.leafs = v.leafs;
	h.leaf_count = v.leaf_count;
	h.root = v.models[model].headnode[i];
	if (i == 0) {
		h.nodes = v.nodes;
		h.node_count = v.node_count;
	} else {
		h.clipnodes = v.clipnodes;
		h.node_count = v.clipnode_count;
	}
	return h;
}

// Which contents values stop a trace, as a bitmask over -contents (SOLID = -2 →
// bit 2). GoldSrc blocks on CONTENTS_SOLID alone; sky, water, slime and lava are
// passable, which is exactly why a bullet flies through a sky brush on hull 0
// while a player still collides with it on hull 1 (the compiler writes sky as
// solid in the clipnode trees). Exposed so a caller can build, say, a
// sky-blocking or water-blocking view of the same map.
inline constexpr int blocking_bit(int contents) {
	// Contents are small negatives (-1..-15). Anything outside that is corruption;
	// bit 0 is unused by any real contents value, so it never matches a mask.
	return (contents >= 0 || contents < -30) ? 1 : (1 << (-contents));
}
inline constexpr int BLOCK_SOLID = blocking_bit(hop_bsp::CONTENTS_SOLID);
// Every bit blocking_bit can produce for a real contents value (-1..-15). Bit 0 is its
// marker for a corrupt value, and must never end up in a mask of places a mover may be.
inline constexpr int CONTENTS_BITS = 0xFFFE;

template <typename S>
struct hull_trace {
	S fraction = hull_math<S>::lit(1.0);
	S endpos[3];
	S normal[3];
	bool allsolid = true;  // every point along the trace was inside blocking contents
	bool hit = false;      // fraction < 1 and `normal` is meaningful
	// Where a segment that STARTED in blocking contents left them again — the
	// solid->empty crossing, the mirror of the empty->solid one `hit` describes.
	//
	// Quake has no use for it, so its walk steps over the crossing without a glance:
	// the far side is non-blocking, so it just recurses on. Everything needed was
	// already in hand at that moment, which is why recording it costs one branch.
	//
	// Only the FIRST exit is kept, and only when the start was inside solid — a
	// segment that begins in open air sets `exited` false however many brushes it
	// crosses, because leaving a brush it entered mid-flight is what `hit` and a
	// second trace are for.
	// No exit_point: it is the segment at `exit_fraction` by construction, and this struct is
	// built on every sweep the movement kernel runs.
	bool exited = false;        // exit_* are meaningful
	S exit_fraction = hull_math<S>::lit(1.0);
	// Faces OUT of the solid, i.e. roughly along the direction of travel — the
	// opposite convention to `normal`, which faces back against it. Deliberate: an
	// impact normal is what you bounce off, an exit normal is what the surface looks
	// like from the side you emerge on, which is what an exit decal or puff wants.
	S exit_normal[3];

	// Zeroed a component at a time: as zero-initialisers GCC gathers them into a memset
	// call, a fiftieth of a trace on the GBA.
	hull_trace() {
		for (int i = 0; i < 3; ++i) endpos[i] = normal[i] = exit_normal[i] = S{};
	}
};

// Signed distance of `p` from a plane. Solid is the back side (d < 0).
template <typename S>
inline S plane_dist(const typename hull_math<S>::plane &pl, const S p[3]) {
	return (pl.type < 3)
		? p[pl.type] - pl.dist
		: hull_math<S>::dot(pl, p) - pl.dist;
}

// Contents at `p` with every plane distance biased by `bias`. This does NOT inflate
// the hull, and it is worth being blunt about why, because the name it used to have
// said it did: solid is the back side of a plane only when the descent goes that way,
// and roughly half of any brush's planes have solid on the FRONT. Biasing every
// distance the same way therefore grows the solid on some faces and shrinks it on the
// others — a brush does not inflate, it TRANSLATES by `bias` along each axis.
//
// A nonzero bias is therefore only ever the STUCK_SLOP band, which asks a directional
// question ("is a mover resting ON this surface, rather than in it") that a symmetric
// inflation cannot express anyway, and which the six-axis probes in hull_push_out are
// what actually decide. Symmetric inflation is expressed instead by the crosspoint
// back-off in recursive_hull_check, which needs no bias at all.
template <bool Clip, typename S>
inline int point_contents_in(const hull<S> &h, int num, const S p[3], S bias) {
	while (num >= 0) {
		if (num >= h.node_count) return hop_bsp::CONTENTS_SOLID;
		S d = plane_dist(h.planes[h.template planenum_in<Clip>(num)], p) - bias;
		num = h.template child_in<Clip>(num, d < 0 ? 1 : 0);
	}
	return num;
}

// The walk above, reading the hull's tree in whichever format it has.
template <typename S>
inline int hull_point_contents_biased(const hull<S> &h, int num, const same_t<S> p[3],
                                      same_t<S> bias) {
	return h.clipnodes ? point_contents_in<true>(h, num, p, bias)
	                   : point_contents_in<false>(h, num, p, bias);
}

// Contents at point `p` (GoldSrc space), descending from node `num`.
template <typename S>
inline int hull_point_contents(const hull<S> &h, int num, const same_t<S> p[3]) {
	return hull_point_contents_biased(h, num, p, S{});
}

// The nearest bounding plane of the leaf containing `p`, as an outward push-out
// (`normal`, `depth`). BSP leaves are convex, so the splitting plane crossed with
// the smallest margin during the descent IS the closest surface of that LEAF.
// Returns false if `p` isn't inside blocking contents.
//
// Only a fallback for hull_push_out — the nearest face of a leaf is very often not a
// way out of the SOLID, see there.
template <bool Clip, typename S>
inline bool nearest_leaf_plane_in(const hull<S> &h, int num, const S p[3], int blocking,
                                  S normal[3], S &depth) {
	using M = hull_math<S>;
	S best = M::huge();
	S best_n[3] = { S{}, S{}, M::lit(1.0) };
	while (num >= 0) {
		if (num >= h.node_count) return false;
		const typename M::plane &pl = h.planes[h.template planenum_in<Clip>(num)];
		S d = plane_dist(pl, p);
		// best_n is the way OUT through this plane: descending to the back means
		// the plane bounds the cell from above, so out is +normal; to the front
		// means it bounds from below, so out is -normal.
		S mag = d < 0 ? -d : d;
		if (mag < best) {
			best = mag;
			for (int i = 0; i < 3; ++i) best_n[i] = d < 0 ? M::n(pl.normal[i]) : -M::n(pl.normal[i]);
		}
		num = h.template child_in<Clip>(num, d < 0 ? 1 : 0);
	}
	if ((blocking & blocking_bit(num)) == 0) return false;
	normal[0] = best_n[0];
	normal[1] = best_n[1];
	normal[2] = best_n[2];
	depth = best;
	return true;
}

// The walk above, reading the hull's tree in whichever format it has.
template <typename S>
inline bool hull_nearest_leaf_plane(const hull<S> &h, int num, const same_t<S> p[3],
                                    int blocking, same_t<S> normal[3], same_t<S> &depth) {
	return h.clipnodes ? nearest_leaf_plane_in<true>(h, num, p, blocking, normal, depth)
	                   : nearest_leaf_plane_in<false>(h, num, p, blocking, normal, depth);
}

// The mover's own axes, in the hull's frame. A GoldSrc hull trace reduces the mover
// to a point and expands every plane by how far the mover reaches along that plane's
// normal — and "how far" depends on which way the mover is TURNED. The expansion is a
// Minkowski sum, and the Minkowski sum of a tilted box is not the sum of its bounding
// box: a 7x1x3 bone standing on its end reaches 3.5 units down, lying flat it reaches
// 0.5, and a trace that reads the unrotated box gets 0.5 either way.
//
// Column j is the mover's local axis j expressed in GoldSrc space. `oriented` is false
// for the identity, which is every non-rotating body — players, projectiles, doors —
// and takes the cheap path through box_support unchanged.
// `hext` is the half-extent along each of those axes and `radius` rounds the whole
// thing off, so one struct describes both shapes a hull expansion can carry exactly:
// a box is (hext, radius 0), and a capsule is a degenerate box with only its spine —
// hext = (half_length, 0, 0) — plus its radius. Both reduce to ONE symmetric offset
// per plane, which is all a Minkowski-expanded hull can hold.
template <typename S>
struct mover_basis {
	S axis[3][3] = { { hull_math<S>::lit(1.0), S{}, S{} },
	                 { S{}, hull_math<S>::lit(1.0), S{} },
	                 { S{}, S{}, hull_math<S>::lit(1.0) } };
	S hext[3] = {};
	S radius = {};
	// Support along each of the hull's OWN axes. An axial plane's normal is a world
	// axis, so its offset is one of these three and never a dot product — and axial
	// planes are the overwhelming majority in a BSP, which is what keeps an oriented
	// trace costing about what an axis-aligned one does. Also the mover's world-aligned
	// bound, which is what the eject budget and the six-axis probes measure with.
	S axial[3] = {};
	bool oriented = false;
};

// The basis of everything that does not turn.
template <typename S> inline constexpr mover_basis<S> identity_basis {};

// The support function of a box: how far half-extents `half`, turned by `b`, reach
// past their centre along `n`. Axis-aligned this is the familiar |n|.half; turned, it
// is the same sum taken against the mover's own axes, sum_j |n.m_j| * half_j.
template <typename N, typename S>
inline S box_support(const N n[3], const same_t<S> half[3], const mover_basis<S> &b) {
	if (!b.oriented) return hull_math<S>::support(n, half);
	// Oriented, the shape describes itself: `half` is the caller's axis-aligned bound
	// and no longer the right answer. A capsule's spine contributes |n.axis| * half and
	// its roundness a flat radius, which is the exact support of a capsule.
	S sum = b.radius;
	for (int j = 0; j < 3; ++j) {
		if (b.hext[j] == 0) continue;
		const S d = hull_math<S>::dot_col(n, b.axis, j);
		sum += (d < 0 ? -d : d) * b.hext[j];
	}
	return sum;
}

// The box feature that touches a surface whose outward normal is `n`, as an offset
// from the box's centre: its support point along -n.
//
// The TIE is the whole point of this function. When one of the box's axes lies
// parallel to the surface, "which end of it touches" has no answer — both ends do,
// equally — and picking one anyway puts the contact at a CORNER of a box that is lying
// FLAT. The floor then holds the box up off to one side of its own centre, and the
// impulse that should just support it becomes a torque instead. That is what spun a
// gib resting on flat ground to 37 rad/s when the walk-back tried the raw corner, and
// it is why the witness has sat at the centre ever since.
//
// hop already solves this everywhere else: support() for an aa_box returns the axis
// MIDPOINT when the direction component is exactly zero (math/support.h), which is
// what makes debris bed down on a face against the aa_box floor. Two things differ
// against a BSP plane. The dot is float noise near zero rather than zero, so the tie
// needs a band and not an equality. And a hard edge on that band would snap the
// contact from face centre to corner as a body settled through it, so ramp across it
// instead: a single contact point is standing in for the resultant of a pressure
// PATCH, and that resultant really does travel continuously out from the middle of a
// face toward an edge as the body tips onto it.
template <typename S>
inline void box_support_point(const same_t<S> n[3], const same_t<S> half[3],
                              const mover_basis<S> &b, same_t<S> out[3]) {
	using M = hull_math<S>;
	out[0] = out[1] = out[2] = S{};
	const S *h = b.oriented ? b.hext : half;
	for (int j = 0; j < 3; ++j) {
		if (h[j] == 0) continue;
		const S m[3] = { b.axis[0][j], b.axis[1][j], b.axis[2][j] };
		const S c = n[0] * m[0] + n[1] * m[1] + n[2] * m[2];
		const S a = c < 0 ? -c : c;
		// Smoothstep from "tied, take the midpoint" to "decided, take the end".
		S w = a / M::lit(CONTACT_TIE_BAND);
		if (w >= M::lit(1.0)) w = M::lit(1.0);
		else w = w * w * (M::lit(3.0) - M::lit(2.0) * w);
		if (w <= S{}) continue;
		const S k = (c < 0 ? h[j] : -h[j]) * w;
		out[0] += k * m[0];
		out[1] += k * m[1];
		out[2] += k * m[2];
	}
	// Round it off. The spine gives a capsule WHERE along its length it touches; the
	// surface itself is one radius further out along -n. The smoothstep above is what
	// keeps this honest as a rod comes level: both ends support it equally there, so
	// the tie pulls the point back to the middle rather than picking an arbitrary end
	// and handing a level rod a lever arm it does not have.
	if (b.radius > 0)
		for (int i = 0; i < 3; ++i) out[i] -= n[i] * b.radius;
}

// The turned box's own axis-aligned bound, per axis: its reach along each world axis.
// This is what bounds an eject and what the six-axis overlap probes measure with, both
// of which ask "how far does the mover reach THAT way" in hull axes rather than the
// mover's own.
template <typename S>
inline void box_world_half(const same_t<S> half[3], const mover_basis<S> &b,
                           same_t<S> out[3]) {
	for (int i = 0; i < 3; ++i) out[i] = b.oriented ? b.axial[i] : half[i];
}

// Fill the axial cache. Called once, when the basis is built.
template <typename S>
inline void set_axial(mover_basis<S> &b) {
	for (int i = 0; i < 3; ++i) {
		S e[3] = {};
		e[i] = hull_math<S>::lit(1.0);
		b.axial[i] = box_support(e, b.hext, b);
	}
}

// How a sweep treats surfaces it passes near. Resolved once by hull_sweep and carried
// down the descent: both members are invariant for a whole trace, and re-deriving them
// per node in a self-recursive walk is work the compiler cannot hoist.
//
// THREE different mechanisms, which is why they are separate fields rather than one
// signed number.
//
// `half` is the mover's own box, and it is the only one that expands the hull as a
// Minkowski sum: every plane is pushed out by the box's extent along that plane's
// normal, on BOTH sides, so the descent itself sees a mover of size rather than a
// point. That per-plane, per-side push is the part a single biased distance cannot
// express (see hull_point_contents_biased) — and it has to be in the DESCENT, not
// just the crosspoint: a walk that decides "both ends are on the front side" from the
// bare plane never reaches the split at all, so a mover skimming a floor is waved
// through until its traced point is genuinely inside the brush. That is what dropped
// a corpse half its own height into the floor before anything stopped it.
//
// `grow` is the speculative contact margin. It is deliberately NOT an expansion: it
// only holds the crosspoint that much further off a plane the segment does cross, so
// a mover that gets stopped is stopped a hair early. Bodies resting against surfaces
// are found by the overlap path, not by inflating every sweep.
//
// `bias` is the STUCK_SLOP plane TRANSLATION, whose question is directional ("is this
// mover resting on the surface, or in it") and which no symmetric expansion expresses.
template <typename S>
struct sweep_skin {
	S half[3] = {};                // mover half-extents (GoldSrc units); expands the hull
	S grow = {};                   // >= 0: crosspoint back-off (speculative margin)
	S bias = {};                   // <= 0: the STUCK_SLOP plane translation, or 0 for none
	bool boxed = false;            // any half-extent nonzero — keeps the point walk free of the math
	// The mover's axes; identity for everything that does not turn. Pointed at rather than
	// held: a sweep is built per query, and copying a basis into each was a twentieth of a
	// trace on the GBA. It is read only during the sweep it was handed to.
	const mover_basis<S> *basis = &identity_basis<S>;
};

// How far the mover's box reaches past its centre along `pl`'s normal: the amount
// that plane moves outward when the hull is expanded for this box. Axial planes
// (pl.type < 3, the overwhelming majority in a BSP) read one extent directly — but
// only for an axis-aligned mover, since a turned box does not line up with them.
template <typename S>
inline S plane_offset(const typename hull_math<S>::plane &pl, const same_t<S> half[3],
                      const mover_basis<S> &b) {
	if (pl.type < 3) return b.oriented ? b.axial[pl.type] : half[pl.type];
	return box_support(pl.normal, half, b);
}

// Quake's SV_RecursiveHullCheck. Sweeps the point p1→p2 (GoldSrc space) through
// the hull, splitting the segment at every plane crossing. Returns false once the
// trace has been stopped.
template <bool Clip, bool Boxed, typename S>
inline bool recursive_hull_check_in(const hull<S> &h, int num, S p1f, S p2f,
                                    const S p1[3], const S p2[3], int blocking,
                                    hull_trace<S> &tr, const sweep_skin<S> &skin) {
	using M = hull_math<S>;
	if (num < 0) {
		if ((blocking & blocking_bit(num)) == 0) tr.allsolid = false;
		return true;
	}
	if (num >= h.node_count) return false;

	const typename M::plane &pl = h.planes[h.template planenum_in<Clip>(num)];
	const S t1 = plane_dist(pl, p1) - skin.bias;
	const S t2 = plane_dist(pl, p2) - skin.bias;
	// The plane, pushed out by the mover's box. `off` is 0 for a point walk, which
	// is every trace against a sized hull (1..3): those trees are already expanded
	// for their box by the compiler, so expanding again would double-count. Boxed is
	// skin.boxed, fixed for the walk.
	const S off = Boxed ? plane_offset(pl, skin.half, *skin.basis) : S{};

	if (t1 >= off && t2 >= off)   return recursive_hull_check_in<Clip, Boxed>(h, h.template child_in<Clip>(num, 0), p1f, p2f, p1, p2, blocking, tr, skin);
	if (t1 < -off && t2 < -off)   return recursive_hull_check_in<Clip, Boxed>(h, h.template child_in<Clip>(num, 1), p1f, p2f, p1, p2, blocking, tr, skin);

	// Split, keeping the crosspoint this far on the near side of the EXPANDED plane.
	// Which child the mover starts in is read from the direction of travel rather
	// than the sign of t1: inside the band [-off, off] its box straddles the plane
	// and the sign says nothing about where it came from.
	const S eps = M::lit(DIST_EPSILON) + skin.grow;
	int side;
	S frac;
	//
	// The crosspoint is never past p2: the walk only splits where p2 is inside the band, so
	// the distance to the backed-off plane is less than the distance travelled. It can be
	// behind p1, when p1 is already within the back-off -- every resting ground probe --
	// and then it is p1 itself, without a divide.
	if (t1 > t2) {          // travelling toward the back side
		side = 0;
		const S ahead = t1 - off - eps;
		frac = ahead < 0 ? S{} : ahead / (t1 - t2);
	} else if (t1 < t2) {   // travelling toward the front side
		side = 1;
		const S ahead = t1 + off + eps;
		frac = ahead > 0 ? S{} : ahead / (t1 - t2);
	} else {
		// Exactly parallel and inside the band — a box sliding along a surface it
		// rests on, the most ordinary pose there is. Walk the side it is on over the
		// whole segment; the far-side test below then lands at p2, so any contact it
		// reports is at fraction 1 and costs the mover no motion. Blocking here
		// instead would freeze every body the moment it touched a floor.
		side = (t1 >= 0) ? 0 : 1;
		frac = M::lit(1.0);
	}

	S midf = p1f + (p2f - p1f) * frac;
	S mid[3];
	for (int i = 0; i < 3; ++i) mid[i] = p1[i] + frac * (p2[i] - p1[i]);

	if (!recursive_hull_check_in<Clip, Boxed>(h, h.template child_in<Clip>(num, side), p1f, midf, p1, mid, blocking, tr, skin))
		return false;

	if ((blocking & blocking_bit(
	         point_contents_in<Clip>(h, h.template child_in<Clip>(num, side ^ 1), mid, skin.bias))) == 0) {
		// The far side is open and everything walked so far was solid: this plane is
		// where the segment gets OUT. `tr.allsolid` is the test for "still inside what
		// we started in" — it is cleared by the first non-blocking leaf, and the
		// near-side recursion above has already visited this split's leaves, so it is
		// true here only if the start was buried and has stayed buried until now.
		if (tr.allsolid && !tr.exited) {
			tr.exited = true;
			tr.exit_fraction = midf;
			// Out of the solid, so the opposite sign to the impact normal below.
			for (int i = 0; i < 3; ++i) tr.exit_normal[i] = side == 0 ? -M::n(pl.normal[i]) : M::n(pl.normal[i]);
		}
		return recursive_hull_check_in<Clip, Boxed>(h, h.template child_in<Clip>(num, side ^ 1), midf, p2f, mid, p2, blocking, tr, skin);
	}

	if (tr.allsolid) return false;  // never got out of the solid area

	// The far side is blocking: this is the impact. The normal faces back along
	// the side we approached from.
	if (side == 0) {
		tr.normal[0] = M::n(pl.normal[0]); tr.normal[1] = M::n(pl.normal[1]); tr.normal[2] = M::n(pl.normal[2]);
	} else {
		tr.normal[0] = -M::n(pl.normal[0]); tr.normal[1] = -M::n(pl.normal[1]); tr.normal[2] = -M::n(pl.normal[2]);
	}
	tr.hit = true;

	// Back up if the crosspoint still landed inside solid — rare, but the epsilon
	// nudge can't save every degenerate plane pair.
	while ((blocking & blocking_bit(point_contents_in<Clip>(h, h.root, mid, skin.bias))) != 0) {
		frac -= M::lit(0.1);
		if (frac < 0) {
			tr.fraction = midf;
			for (int i = 0; i < 3; ++i) tr.endpos[i] = mid[i];
			return false;
		}
		midf = p1f + (p2f - p1f) * frac;
		for (int i = 0; i < 3; ++i) mid[i] = p1[i] + frac * (p2[i] - p1[i]);
	}

	tr.fraction = midf;
	for (int i = 0; i < 3; ++i) tr.endpos[i] = mid[i];
	return false;
}

// The walk above, reading the hull's tree in whichever format it has, for a point or a box.
template <typename S>
inline bool recursive_hull_check(const hull<S> &h, int num, same_t<S> p1f, same_t<S> p2f,
                                 const same_t<S> p1[3], const same_t<S> p2[3], int blocking,
                                 hull_trace<S> &tr, const sweep_skin<S> &skin) {
	if (h.clipnodes)
		return skin.boxed ? recursive_hull_check_in<true, true>(h, num, p1f, p2f, p1, p2, blocking, tr, skin)
		                  : recursive_hull_check_in<true, false>(h, num, p1f, p2f, p1, p2, blocking, tr, skin);
	return skin.boxed ? recursive_hull_check_in<false, true>(h, num, p1f, p2f, p1, p2, blocking, tr, skin)
	                  : recursive_hull_check_in<false, false>(h, num, p1f, p2f, p1, p2, blocking, tr, skin);
}

// Full point sweep through one hull, GoldSrc space in and out.
template <typename S>
inline hull_trace<S> hull_sweep_skin(const hull<S> &h, const same_t<S> start[3],
                                           const same_t<S> end[3], int blocking,
                                           const sweep_skin<S> &skin) {
	hull_trace<S> tr;
	for (int i = 0; i < 3; ++i) tr.endpos[i] = end[i];
	if (!h.valid()) { tr.allsolid = false; return tr; }
	recursive_hull_check(h, h.root, S{}, hull_math<S>::lit(1.0), start, end, blocking, tr, skin);
	return tr;
}

// A skin for a mover of size `half` (GoldSrc units), with `grow` as its speculative
// crosspoint back-off. All-zero half extents give the plain point walk back.
template <typename S>
inline sweep_skin<S> box_skin(const S half[3], same_t<S> grow,
                                    const mover_basis<S> &basis = identity_basis<S>) {
	sweep_skin<S> s;
	s.grow = grow;
	s.basis = &basis;
	for (int i = 0; i < 3; ++i) {
		s.half[i] = half[i];
		if (half[i] != 0) s.boxed = true;
	}
	return s;
}

// The ordinary point sweep, stopped `grow` short of whatever it crosses.
template <typename S>
inline hull_trace<S> hull_sweep(const hull<S> &h, const same_t<S> start[3],
                                      const same_t<S> end[3], int blocking = BLOCK_SOLID,
                                      same_t<S> grow = S{}) {
	sweep_skin<S> skin;
	skin.grow = grow;
	return hull_sweep_skin(h, start, end, blocking, skin);
}

// The same sweep for a mover with size: the hull is expanded by `half` as the walk
// descends it (see sweep_skin), so the box stops ON surfaces instead of passing
// through them until its centre is inside.
template <typename S>
inline hull_trace<S> hull_sweep_box(const hull<S> &h, const same_t<S> start[3],
                                          const same_t<S> end[3], int blocking,
                                          const same_t<S> half[3], same_t<S> grow,
                                          const mover_basis<S> &basis = identity_basis<S>) {
	return hull_sweep_skin(h, start, end, blocking, box_skin(half, grow, basis));
}

// A sweep against the hull translated inward by STUCK_SLOP — the same band the stuck
// test and the push-out already measure against, so a mover resting exactly ON a
// surface is not treated as starting inside it. Named rather than spelled as a
// negative margin: it is a different mechanism, not a smaller one.
template <typename S>
inline hull_trace<S> hull_sweep_stuck_band(const hull<S> &h, const same_t<S> start[3],
                                                 const same_t<S> end[3], int blocking,
                                                 const same_t<S> *half = nullptr,
                                                 const mover_basis<S> &basis = identity_basis<S>) {
	sweep_skin<S> skin = half ? box_skin(half, S{}, basis) : sweep_skin<S>{};
	skin.bias = -hull_math<S>::lit(STUCK_SLOP);
	return hull_sweep_skin(h, start, end, blocking, skin);
}

// A sweep whose start sits EXACTLY on the surface it is driving into.
//
// Quake's hull walk calls a start on a plane solid and gives up with no surface at all,
// so `!hit` reads as "nothing in the way" — and that pose is precisely where
// depenetration leaves a body. Back off by twice DIST_EPSILON (the epsilon traces
// already keep endpoints off surfaces by), trace from strictly outside, and re-express
// the fraction on the caller's segment, which is shorter by `back` at the front.
//
// Moving AWAY from a flush surface needs no special case: backing off puts the start
// inside the solid it is leaving, the walk gives up again, and the move stays free.
template <typename S>
inline hull_trace<S> hull_sweep_off_surface(const hull<S> &h, const same_t<S> start[3],
                                                  const same_t<S> end[3], int blocking,
                                                  const same_t<S> *half = nullptr,
                                                  const mover_basis<S> &basis = identity_basis<S>) {
	using M = hull_math<S>;
	S dir[3];
	for (int i = 0; i < 3; ++i) dir[i] = end[i] - start[i];
	const S len = M::length(dir);
	if (len <= 0) return hull_trace<S>{};  // a miss
	const S back = M::lit(DIST_EPSILON * 2.0);
	S from[3];
	for (int i = 0; i < 3; ++i) from[i] = start[i] - dir[i] / len * back;
	hull_trace<S> nudged = half ? hull_sweep_box(h, from, end, blocking, half, S{}, basis)
	                            : hull_sweep(h, from, end, blocking, S{});
	if (!nudged.hit) return hull_trace<S>{};
	nudged.fraction = (nudged.fraction * (len + back) - back) / len;
	if (nudged.fraction < 0) nudged.fraction = S{};
	return nudged;
}


// How far `p` sits inside blocking contents along `dir`, or -1 when it is still
// inside at `limit`.
//
// Measured by sweeping the point from the far end BACK to `p`, which is the ordinary
// empty→solid trace the hull walk is built for and stops exactly on the surface.
// Sweeping outward from `p` instead would start inside solid — Quake's startsolid,
// which reports no surface and no distance, and is the whole reason a point already
// embedded has to be handled separately in the first place.
// How far `p` has to travel along `dir` to stop being inside solid — the distance to the
// FIRST free space that way, within `limit`.
//
// It is measured by sweeping OUT from p with the blocking set inverted, so what stops the
// ordinary hull walk is free space rather than solid. Reading it off a sweep that runs the
// other way — from the far end of the budget back toward p, which is how this began, since
// a forward trace out of solid is the one case Quake's walk has nothing to say about — gets
// the wrong surface whenever a SECOND solid stands between p and the end of the budget: the
// backward sweep stops on the far side of the outermost one and calls the whole span the
// depth. ww_2fort's lifts are the case that showed it. A player standing on the deck has the
// hull of the ropes above them, a clear 33 units over their head, and the moment the rising
// deck put them one centimetre inside, the way out measured 48 units instead of one — so
// move_and_slide's recovery launched them a metre and a quarter into the air, and the lift
// read that as a rider it could not lift clear and reversed.
//
// Shrunk by STUCK_SLOP for the same reason hull_push_out is (see there): a candidate that
// lands ON a floor is a place the mover can be, and rejecting it leaves only candidates that
// exit the model completely.
// How far along `dir` the solid ends, or -1 when it does not within `limit`.
//
// `verified`, when given, reports whether the far end was confirmed to be open air. One
// measurement answers both: a caller that wants certainty uses the flag, and
// hull_push_out prefers a confirmed exit while still accepting an unconfirmed one over
// its leaf-plane fallback. Measuring twice -- once unbiased, once against the hull shrunk
// by STUCK_SLOP -- was tried, and the second mechanism is plane TRANSLATION, which this
// file warns is not an inward shrink (see hull_point_contents_biased) and so can diverge
// from the first on a non-axial plane.
template <typename S>
inline S hull_inside_distance(const hull<S> &h, int root, const same_t<S> p[3],
                              const same_t<S> dir[3], same_t<S> limit, int blocking,
                              bool *verified = nullptr) {
	using M = hull_math<S>;
	if (verified) *verified = false;
	const S away[3] = {
		p[0] + dir[0] * limit, p[1] + dir[1] * limit, p[2] + dir[2] * limit
	};
	hull_trace<S> tr = hull_sweep(h, p, away, ~blocking & CONTENTS_BITS);
	if (!tr.hit) return M::lit(-1.0);  // nothing but solid this way, as far as the budget reaches
	// The crosspoint sits DIST_EPSILON on the near side of the plane it stopped at, which
	// here is the inside, so the free space starts that much further out.
	const S d_true = limit * tr.fraction + M::lit(DIST_EPSILON);

	// Confirm it really is open air there. The sweep can stop at a plane the point is
	// already sitting ON: a contents descent sends distance zero to the FRONT child, so at
	// a brush seam the floor's expanded top plane reads as empty at exactly its own height,
	// and a probe heading DOWN off that seam looks like it reaches free space a hundredth
	// of a unit away when it is in fact going deeper into the floor. Being the shortest,
	// that phantom then wins the search -- which is how the push-out came to point into the
	// floor a mover was standing on.
	//
	// d_true is ON that plane, give or take rounding. In double the rounding is far too
	// small to matter; fixed16 always rounds the crosspoint short, back inside the solid,
	// and would confirm nothing, so it looks M::past further on (0 in double).
	const S d_at = d_true + M::past(limit);
	const S at[3] = {
		p[0] + dir[0] * d_at, p[1] + dir[1] * d_at, p[2] + dir[2] * d_at
	};
	if (verified)
		*verified = (blocking & blocking_bit(hull_point_contents(h, root, at))) == 0;

	// Less the band: the geometry is probed as it really is, and the mover is left
	// STUCK_SLOP inside rather than resolved to exactly zero overlap -- deliberately, so a
	// body resting on a surface does not flip between stuck and free (see STUCK_SLOP, and
	// test_solid_starting_stuck_reports_overlap, which pins the reported depth at the true
	// penetration less the band).
	const S d = d_true - M::lit(STUCK_SLOP);
	return d > 0 ? d : S{};
}

// Is this push-out answer pointing back into the surface the mover was swept through?
//
// `prefer` is the model's own travel over the last frame at the mover's position. A mover
// that ends up inside a moving brush entity got there by being overtaken by it, so it
// entered through the face on the side that entity came from — and an exit pointing the
// other way goes deeper into the model and out its far side. On ww_golem that is a cockpit
// rider leaving through the back of the golem: the body's rear wall is 48 units thick in
// hull 1 against a 32-unit hull, so from past its midplane the shortest verified exit is
// the outside face, and it is both the nearest and completely wrong.
//
// Two things keep this narrow, because the evidence is weak:
//
//   * Only the LARGER horizontal component of `prefer` votes. A motion is dominated by one
//     axis in practice, the other component is usually float dust, and letting dust vote
//     refused poses that had a perfectly good answer. The up axis never votes at all: a
//     mover is nearly always a hair inside the surface it STANDS on, where the short exit
//     is up and up is right, while a deck bobbing downward is receding from its rider
//     rather than overtaking them — the proxy is simply wrong there, half the time.
//   * Only past the depth this model could have reached in one frame. Shallower than that,
//     the overlap IS this frame's travel, the near face is the one just crossed, and the
//     nearest exit is right whichever way it points. That is the ordinary graze every
//     mover leaning on a moving brush has, every frame. (It assumes the recovery clears a
//     graze each frame, which it does, being uncapped per iteration.)
template <typename S>
inline bool against_the_sweep(const S dir[3], same_t<S> dist, const same_t<S> *prefer) {
	if (prefer == nullptr) return false;
	const S ax = prefer[0] < 0 ? -prefer[0] : prefer[0];
	const S ay = prefer[across_axis] < 0 ? -prefer[across_axis] : prefer[across_axis];
	const int axis = ax >= ay ? 0 : across_axis;
	const S want = prefer[axis];
	if (dir[axis] * want >= 0) return false;  // not pointing against the sweep
	const S travel = want < 0 ? -want : want;
	return dist > travel + hull_math<S>::lit(STUCK_SLOP);
}

// The shortest push that actually gets `p` OUT of blocking contents (`normal`,
// `depth`), searched along the six axes out to the mover's own `extent` on each.
// Returns false if `p` isn't inside blocking contents.
//
// The obvious rule — nearest bounding plane of the leaf `p` landed in — is wrong far
// more often than it looks. The compiler cuts a solid region into many convex cells,
// so most of a leaf's faces open onto the next cell of the same brush: surveyed over
// ww_golem's golem body and its worldspawn, the nearest leaf plane is a dead end
// about two thirds of the time, at every penetration depth. A small distance is no
// evidence at all that the direction is any good.
//
// The worst case is the one that bit. A player standing on a floor traces as the
// point at feet+36 (hull 1), which is EXACTLY the floor's expanded top plane — so
// when a moving brush entity squeezes them into a wall rising off that floor, a
// zero-distance vertical plane wins over the wall face they actually came through,
// and the push-out comes back with depth 0 pointing into the floor they are standing
// on. Nothing then ejects them, and _body_test_motion reads the vertical normal as
// "flush, not moving into it" and hands back the whole motion — a rider walking out
// through the back of ww_golem's cockpit while it strode along.
//
// Probing instead of deriving means the answer is verified by construction: each
// candidate is a direction we have just traced to open air. Six axis sweeps is what
// nearest_surface already spends on every resting contact, and this runs only on the
// rare path where something is genuinely embedded.
//
// A single axis is often not enough on its own — wedged in a corner where a floor
// meets a wall, every axis probe walks along one of the two surfaces and stays in
// solid, so all six are rejected. That case is handled by the caller instead: the
// recovery loop in _body_test_motion resolves the deepest overlap and re-probes, so
// pass one clears the floor and pass two then finds the wall by a plain axis probe.
// Decomposing a corner over iterations that way is what keeps every reported contact
// a REAL surface. Answering it here in one shot with a diagonal was tried and undone:
// it resolves the same displacement, but the normal it reports is a blend of two
// surfaces belonging to neither, which is precisely what leaves a caller unable to
// tell the floor it stands on from the wall pressing into it.
//
// `prefer`, when given, is how far this model carried the point `p` over the last frame,
// in its own axes (see owner_motion). It never picks an exit of its own: it strikes out
// candidates that point back through the surface the mover was swept through
// (against_the_sweep, above), and the search answers from what is left — provided what is
// left is no FARTHER than the candidate just refused — or says it cannot tell. Keeping it
// a filter rather than a ranking is deliberate. A ranking was tried twice, and both times
// it moved answers at poses that were already correct: a change of winner is also a change
// of depth, and the depth decides which contact the caller's recovery loop resolves first
// and what the next of its four iterations sees. A filter can only remove a wrong answer;
// it cannot promote a worse one — and the distance bound is what holds it to that, because
// a filter with no bound promotes by elimination. Measured on ww_golem: the 8-unit -x exit
// out of the cockpit's rear wall is struck for pointing against the golem's stride, and
// the 28-unit -y exit left standing is a launch clean out of the model's right flank, the
// far-side exit this filter exists to prevent.
//
// `in_solid`, when given, receives the contents test this opens with — the same
// question callers otherwise ask again straight afterwards, at a full root-to-leaf
// descent per traceable per trace.
template <typename S>
inline bool hull_push_out(const hull<S> &h, int root, const same_t<S> p[3], int blocking,
                          const same_t<S> extent[3], same_t<S> normal[3], same_t<S> &depth,
                          bool *in_solid = nullptr, const same_t<S> *prefer = nullptr) {
	using M = hull_math<S>;
	const bool solid =
		(blocking & blocking_bit(hull_point_contents_biased(h, root, p, -M::lit(STUCK_SLOP)))) != 0;
	if (in_solid) *in_solid = solid;
	if (!solid)
		return false;

	S best = S{};
	S best_dir[3] = {};
	bool found = false;
	// Two answers per axis, kept apart: one whose far end was confirmed to be open air, and
	// one that was not. A confirmed exit always wins; an unconfirmed one is still better than
	// the leaf plane below, which for a mover wedged where a wall meets a floor is the seam at
	// distance nothing and pushes it UP rather than out.
	S loose_best = S{};
	S loose_dir[3] = {};
	bool loose_found = false;
	// The nearest candidate `prefer` refused, which bounds the whole answer: every
	// surviving candidate farther than it is a BIGGER displacement than the one we just
	// called wrong, and committing to it is the promotion a filter may not make (see
	// `prefer`). Past that distance the honest answer is no direction at all.
	S nearest_struck = S{};
	bool struck_found = false;
	auto consider = [&](const S dir[3], S limit) {
		bool verified = false;
		const S d = hull_inside_distance(h, root, p, dir, limit, blocking, &verified);
		if (d < 0) return;
		for (int i = 0; i < 3; ++i) {
			const S mag = dir[i] < 0 ? -dir[i] : dir[i];
			if (mag * d > extent[i]) return;  // overruns the mover's own size on this axis
		}
		// Not a candidate at all, rather than a candidate that loses: refusing only the
		// WINNER throws away every runner-up with it, and on ww_golem that left a rider
		// 18 units into the rear wall with no correction from the control brush whose
		// other three faces were all perfectly good exits.
		if (against_the_sweep(dir, d, prefer)) {
			if (!struck_found || d < nearest_struck) {
				nearest_struck = d;
				struck_found = true;
			}
			return;
		}
		if (verified) {
			if (!found || d < best) {
				best = d;
				best_dir[0] = dir[0]; best_dir[1] = dir[1]; best_dir[2] = dir[2];
				found = true;
			}
		} else if (d > M::lit(STUCK_SLOP) && (!loose_found || d < loose_best)) {
			// Unconfirmed AND going nowhere is the phantom this whole search exists to
			// dodge: a contents descent sends distance zero to the FRONT child, so the
			// plane a mover is sitting ON reads as empty at its own height and a probe
			// heading into it reports free air a hundredth of a unit away. It is
			// unconfirmed precisely because the far end is still solid, and being the
			// shortest it wins the unconfirmed pool over a real 14-unit exit — measured
			// on the wall-on-floor fixture, where it hands back "down, into the floor
			// you are standing on", the original golem-cockpit answer. A confirmed
			// candidate at the same distance is a different thing (a mover a hair inside
			// a wall, where zero push IS the answer) and still counts.
			loose_best = d;
			loose_dir[0] = dir[0]; loose_dir[1] = dir[1]; loose_dir[2] = dir[2];
			loose_found = true;
		}
	};

	const S o = M::lit(1.0), z = S{};
	const S AXES[6][3] = {
		{ o, z, z }, { -o, z, z }, { z, o, z }, { z, -o, z }, { z, z, o }, { z, z, -o }
	};
	for (int i = 0; i < 6; ++i) consider(AXES[i], extent[i / 2]);

	// Unconfirmed is what this returned before the confirmation existed, so falling back to
	// it keeps every input that used to get an answer getting the same one: the only cases
	// that change are those where the old answer failed its own verification.
	if (!found && loose_found) {
		best = loose_best;
		best_dir[0] = loose_dir[0]; best_dir[1] = loose_dir[1]; best_dir[2] = loose_dir[2];
		found = true;
	}

	// A refusal bounds every answer, not just its own direction (see `nearest_struck`).
	if (found && struck_found && best > nearest_struck)
		found = false;

	if (found) {
		normal[0] = best_dir[0];
		normal[1] = best_dir[1];
		normal[2] = best_dir[2];
		depth = best;
		return true;
	}
	// The leaf plane is the last resort and gets the same filter: directionless already,
	// it has no business being the one answer that may point out the far side.
	S leaf_n[3], leaf_d = S{};
	if (!hull_nearest_leaf_plane(h, root, p, blocking, leaf_n, leaf_d))
		return false;
	// At distance nothing it is the seam a standing mover's trace point lives on, and
	// pushing along it displaces the mover not at all — the caller reads the pair as
	// "touching, nothing to depenetrate" and sweeps, which for a mover buried in a wall
	// is the free pass through it. Getting here at all means no probe found an exit
	// within budget, so the mover IS buried: say so, with no direction.
	if (leaf_d <= M::lit(STUCK_SLOP))
		return false;
	if (against_the_sweep(leaf_n, leaf_d, prefer))
		return false;
	if (struck_found && leaf_d > nearest_struck)
		return false;
	normal[0] = leaf_n[0]; normal[1] = leaf_n[1]; normal[2] = leaf_n[2];
	depth = leaf_d;
	return true;
}

// True when a trace stopped on the far side of a sky brush — it left the world
// through the sky and struck the void beyond, which is CONTENTS_SOLID like
// everything outside the map. The endpoint sits DIST_EPSILON short of that plane,
// i.e. still inside the sky volume, so its contents is what tells us.
//
// GoldSrc removes a projectile that reaches sky rather than detonating it, which
// is the same statement as "the world does not block you on the way out". Only
// meaningful for a hull that treats sky as passable: for a view that blocks sky
// (the layer-9 body) this is never true, and hulls 1..3 have no sky at all — the
// compiler bakes it solid there, so players still collide with it.
template <typename S>
inline bool stopped_against_sky(const hull<S> &h, const hull_trace<S> &tr, int blocking) {
	if (!tr.hit || (blocking & blocking_bit(hop_bsp::CONTENTS_SKY)) != 0) return false;
	return hull_point_contents(h, h.root, tr.endpos) == hop_bsp::CONTENTS_SKY;
}

} // namespace hopbsp
