/*
	Copyright 2022 flyinghead

	This file is part of Flycast.

    Flycast is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 2 of the License, or
    (at your option) any later version.

    Flycast is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with Flycast.  If not, see <https://www.gnu.org/licenses/>.
 */
#include "ta_ctx.h"
#include "pvr_mem.h"
#include <algorithm>
#include <type_traits>
#include <glm/glm.hpp>
#include <glm/gtc/type_ptr.hpp>

//
// Check if a vertex has NaN or huge x,y,z values
//
static bool is_vertex_inf(const Vertex& vtx)
{
	// manic panic ghosts needs 1.0e25f for x and y
	// Ordered comparisons also reject NaNs. Z deliberately has no lower bound.
	return !(fabsf(vtx.x) <= 1e25f && fabsf(vtx.y) <= 1e25f && vtx.z <= 3.4e37f);
}

// A triangle in a strip always ends with its newest vertex. Keep just
// that index while sorting and recover the other two from strip parity.
struct IndexTrig
{
	u32 last;
	u32 pid;
	f32 z;
};

static bool operator<(const IndexTrig& left, const IndexTrig& right)
{
	return left.z < right.z;
}

// Choose once per autosort pass. Keep each geometry rule confined
// to the title that exercised it, including its other releases.
enum class PanelSort { None, Upright, Glass, Cutout };

static PanelSort panelSortForGame(const std::string& id)
{
	if (id == "BLOPON") // Block Pong-Pong
		return PanelSort::Upright;
	if (id == "SEGA TETRIS" || id == "HDR-0073") // Naomi, Dreamcast
		return PanelSort::Glass;
	if (id == "T17714D50") // Donald Duck
		return PanelSort::Cutout;
	return PanelSort::None;
}

// Use one representative depth for a panel with two vertical edges.
// Its far edge can be flush with a wall, but the interior is in front.
// The midpoint leaves room for effects over the panel. Put a matching
// untextured shade at its front edge, over the side-wall tiles.
static float uprightDepth(const PolyParam& p, const Vertex *v)
{
	if (p.count != 4 || p.isp.CullMode > 1 || !p.tsp.UseAlpha
			|| (p.pcw.Texture && (p.tcw.PixelFmt != Pixel565 || !p.tcw.VQ_Comp)))
		return 0;
	auto vertical = [](const Vertex& a, const Vertex& b) { return a.x == b.x && a.z == b.z; };
	if (v[0].z == v[3].z || v[0].x == v[3].x
			|| !((vertical(v[0], v[1]) && vertical(v[2], v[3]))
				|| (vertical(v[0], v[2]) && vertical(v[1], v[3]))))
		return 0;
	for (int i = 0; i < 4; ++i)
		if (is_vertex_inf(v[i]) || !(v[i].z > 0))
			return 0;
	return p.pcw.Texture ? (v[0].z + v[3].z) * .5f : std::max(v[0].z, v[3].z);
}

// Keep the old minimum for arbitrary meshes. Use a central sample
// for clamped, double-sided cutouts and large single-sided panes.
// A narrow folded rim in front of a pane needs its leading edge.
static float panelDepth(const PolyParam& p, const Vertex *v, PanelSort mode)
{
	if (p.tsp.SrcInstr != 4 || p.tsp.DstInstr != 5 || p.isp.ZWriteDis)
		return 0;
	if (mode == PanelSort::Upright)
		return p.isp.DepthMode == 6 ? uprightDepth(p, v) : 0;
	if (p.isp.DepthMode != 4 || !p.pcw.Texture || p.tcw.PixelFmt != Pixel4444
			|| p.tcw.VQ_Comp || !p.tsp.ClampU || !p.tsp.ClampV)
		return 0;

	const bool cutout = mode == PanelSort::Cutout && p.count == 3 && p.isp.CullMode == 0
			&& p.tsp.UseAlpha && p.pcw.Shadow;
	const bool glass = mode == PanelSort::Glass && p.isp.CullMode >= 2 && !p.tcw.MipMapped && !p.tsp.UseAlpha;
	const bool pane = glass && p.count == 4 && fabsf(v[1].x - v[0].x) >= 64
			&& fabsf(v[2].y - v[0].y) >= 64;
	const bool rim = glass && p.count == 6 && p.isp.CullMode == 3
			&& fabsf(v[1].y - v[0].y) >= 64 && fabsf(v[4].x - v[0].x) <= 32;
	if (!cutout && !pane && !rim)
		return 0;
	float key = 0;
	for (u32 i = 0; i < p.count; ++i)
	{
		if (is_vertex_inf(v[i]) || !(v[i].z > 0))
			return 0;
		key = rim ? std::max(key, v[i].z) : key + v[i].z;
	}
	return rim ? key : key / p.count;
}

static float getProjectedZ(const Vertex *v, const float *mat)
{
	// -1 / z
	return -1 / (mat[2] * v->x + mat[1 * 4 + 2] * v->y + mat[2 * 4 + 2] * v->z + mat[3 * 4 + 2]);
}

static bool isCrazyTaxi2(const std::string& id)
{
	return id == "HDR-0159" || id == "MK-51136" || id == "MK-5113650"
			|| id == "6108041"; // Japanese trial
}

// Transparent, single-sided walls (e.g. the parallel rails in Crazy
// Taxi 2). The far endpoints may be almost level, even though the
// front wall is much nearer along every ray through the back wall.
static bool wallCandidate(const PolyParam& p)
{
	return (p.count == 4 || p.count == 6) && p.isp.DepthMode == 4 && p.isp.CullMode >= 2
			&& p.pcw.Texture && p.tcw.PixelFmt == Pixel1555 && p.tcw.VQ_Comp
			&& p.tcw.MipMapped && p.tsp.SrcInstr == 4 && p.tsp.DstInstr == 5;
}

static float projectedArea(const Vertex *v)
{
	return (v[1].x - v->x) * (v[2].y - v->y) - (v[1].y - v->y) * (v[2].x - v->x);
}

// Move a face towards the end of its texture run only if the other
// face lies behind its plane. Test at every vertex since 1/w is affine
// on screen. Stop at a crossing or a tie. Never use a partial order
// as the comparator to stable_sort.
template<class T>
static void orderWalls(T *items, int count, const rend_context& ctx, const PolyParam *base)
{
	auto poly = [base](const T& item) -> const PolyParam& {
		if constexpr (std::is_same_v<T, PolyParam>)
			return item;
		else
			return base[item.pid];
	};
	for (int i = count - 2; i >= 0; --i)
	{
		const PolyParam& a = poly(items[i]);
		if (!wallCandidate(a) || a.isNaomi2() || a.tcw.full != poly(items[i + 1]).tcw.full)
			continue;
		const Vertex *v = &ctx.verts[a.first];
		float lo = v->z, hi = v->z;
		for (u32 k = 1; k < a.count; k++)
		{
			lo = std::min(lo, v[k].z);
			hi = std::max(hi, v[k].z);
		}
		if (!(lo > 0 && hi > lo * 2))
			continue;

		// Near clipping can leave a sliver followed by a much larger
		// triangle. Prefer the better-conditioned of the two.
		const float area = projectedArea(v);
		if ((a.isp.CullMode == 2) != (area > 0))
			continue;
		const Vertex *t = fabsf(area) >= fabsf(projectedArea(v + 1)) ? v : v + 1;
		const float det = projectedArea(t);
		if (!(fabsf(det) >= 64))
			continue;
		const float z1 = t[1].z - t->z, z2 = t[2].z - t->z;
		const float dx = (z1 * (t[2].y - t->y) - z2 * (t[1].y - t->y)) / det;
		const float dy = (z2 * (t[1].x - t->x) - z1 * (t[2].x - t->x)) / det;
		auto delta = [&](const Vertex& w) {
			return t->z + (w.x - t->x) * dx + (w.y - t->y) * dy - w.z;
		};
		const float eps = hi * 1e-5f;
		bool planar = true;
		for (u32 k = 0; k < a.count; k++)
			planar &= fabsf(delta(v[k])) < eps;
		if (!planar)
			continue;

		int target = i;
		// Bound work even for a long batch of identical materials.
		for (int j = i + 1; j < count && j <= i + 16; ++j)
		{
			const PolyParam& b = poly(items[j]);
			if (a.tcw.full != b.tcw.full || !wallCandidate(b))
				break;
			if (a.first == b.first)
				continue;
			const Vertex *w = &ctx.verts[b.first];
			bool front = false, behind = false;
			for (u32 k = 0; k < b.count; k++)
			{
				const float d = delta(w[k]);
				front |= d > eps;
				behind |= !(d >= -eps);
			}
			if (behind)
				break;
			if (!front)
			{
				// Games also submit the reverse of the same quad.
				if ((b.isp.CullMode == 2) != (projectedArea(w) > 0))
					continue;
				break;
			}
			target = j;
		}
		if (target != i)
			std::rotate(items + i, items + i + 1, items + target + 1);
	}
}

// Neo Geo Battle Coliseum builds the backdrop out of parallel, tilted
// layers. The minimum 1/w of each piece samples a different screen
// position, enough to draw the sky over the folding screen. Compare
// their minimum depths over the same viewport instead. Parallel layers
// have their minimum at the same corner. Don't change vertex depths.
static float ngbcBackdropDepth(const PolyParam& pp, const Vertex *v, bool sprites)
{
	if (pp.count != 4 || !pp.pcw.Texture || !((pp.tcw.PixelFmt == PixelPal8 && pp.tsp.TexU == 6 && pp.tsp.TexV == 6)
			|| (sprites && pp.tcw.PixelFmt == PixelPal4 && pp.tsp.TexU == 0 && pp.tsp.TexV == 4)))
		return 0;
	for (int i = 0; i < 4; ++i)
		if (is_vertex_inf(v[i]))
			return 0;

	const float dx1 = v[1].x - v[0].x, dy1 = v[1].y - v[0].y;
	const float dx2 = v[2].x - v[0].x, dy2 = v[2].y - v[0].y;
	const float det = dx1 * dy2 - dx2 * dy1;
	if (fabsf(det) < 1.f)
		return 0;
	const float dz1 = v[1].z - v[0].z, dz2 = v[2].z - v[0].z;
	const float a = (dz1 * dy2 - dz2 * dy1) / det;
	const float b = (dx1 * dz2 - dx2 * dz1) / det;
	const float z = v[0].z - a * v[0].x - b * v[0].y;
	if (!(z > 0 && fabsf(a * v[3].x + b * v[3].y + z - v[3].z) <= z * 1e-6f))
		return 0;
	return z + std::min(a * 640.f, 0.f) + std::min(b * 480.f, 0.f);
}

// Contact shadows overlap their own sprites at the feet. Only use
// common-plane keys when distinct sprite layers actually compete
// over a vertical span of at least one tile.
static bool overlappingSprites(const PolyParam *pp, int count, const rend_context& ctx)
{
	struct Layer { float left, right, top, bottom, minDepth, key; };
	static std::vector<Layer> layers;
	layers.clear();
	for (int i = 0; i < count; ++i, ++pp)
	{
		if (pp->count != 4 || !pp->pcw.Texture || pp->tcw.PixelFmt != PixelPal4
				|| pp->tsp.TexU != 0 || pp->tsp.TexV != 4)
			continue;
		const Vertex *v = &ctx.verts[pp->first];
		const float key = ngbcBackdropDepth(*pp, v, true);
		if (!(key > 0))
			continue;
		Layer p = {640, 0, 480, 0, v->z, key};
		for (int j = 0; j < 4; ++j)
		{
			p.left = std::min(p.left, v[j].x);
			p.right = std::max(p.right, v[j].x);
			p.top = std::min(p.top, v[j].y);
			p.bottom = std::max(p.bottom, v[j].y);
			p.minDepth = std::min(p.minDepth, v[j].z);
		}
		if (p.bottom - p.top < 32 || p.left >= p.right)
			continue;
		for (const Layer& q : layers)
			if (p.left < q.right && q.left < p.right
					&& std::min(p.bottom, q.bottom) - std::max(p.top, q.top) >= 32
					&& fabsf(p.key - q.key) > p.key * 1e-5f
					&& ((q.minDepth <= p.minDepth) != (q.key <= p.key)))
				return true;
		if (layers.size() == 128)
			return false;
		layers.push_back(p);
	}
	return false;
}

void sortTriangles(rend_context& ctx, RenderPass& pass, const RenderPass& previousPass)
{
	int first = previousPass.tr_count;
	int count = pass.tr_count - first;
	if (count == 0)
		return;

	const PolyParam * const pp_base = &ctx.global_param_tr[first];
	static std::vector<IndexTrig> triangleList;
	triangleList.clear();
	triangleList.reserve(ctx.verts.size() - pp_base->first);

	const PanelSort panels = panelSortForGame(settings.content.gameId);
	const bool ngbc = settings.content.gameId == "NEOGEO_BATTLE_COLISEUM";
	const bool sprites = ngbc && overlappingSprites(pp_base, count, ctx);
	for (int pid = 0; pid < count; ++pid)
	{
		const PolyParam& pp = pp_base[pid];
		if (pp.count < 3)
			continue;

		const Vertex *v = &ctx.verts[pp.first];
		if (pp.isNaomi2())
		{
			const float *mat = ctx.matrices[pp.mvMatrix].mat;
			float z0 = getProjectedZ(v, mat);
			float z1 = getProjectedZ(v + 1, mat);
			for (u32 i = 2; i < pp.count; ++i)
			{
				const float z2 = getProjectedZ(v + i, mat);
				triangleList.push_back({pp.first + i, (u32)pid, std::min(z0, std::min(z1, z2))});
				z0 = z1;
				z1 = z2;
			}
			continue;
		}

		if (ngbc)
		{
			const float key = ngbcBackdropDepth(pp, v, sprites);
			if (key > 0)
			{
				triangleList.push_back({pp.first + 2, (u32)pid, key});
				triangleList.push_back({pp.first + 3, (u32)pid, key});
				continue;
			}
		}

		if (panels != PanelSort::None && pp.count <= 6)
		{
			const float key = panelDepth(pp, v, panels);
			if (key > 0)
			{
				for (u32 i = 2; i < pp.count; ++i)
					triangleList.push_back({pp.first + i, (u32)pid, key});
				continue;
			}
		}

		// After a rejected vertex, wait for three consecutive valid ones.
		// Winding still follows the original strip, including skipped vertices.
		u32 valid = 0;
		for (u32 i = 0; i < pp.count; ++i)
		{
			if (is_vertex_inf(v[i]))
			{
				valid = 0;
				continue;
			}
			if (++valid < 3)
				continue;
			const u32 odd = i & 1;
			const float z = std::min(v[i - 2 + odd].z, v[i - 1 - odd].z);
			triangleList.push_back({pp.first + i, (u32)pid, std::min(z, v[i].z)});
		}
	}

	std::stable_sort(triangleList.begin(), triangleList.end());
	if (isCrazyTaxi2(settings.content.gameId))
		orderWalls(triangleList.data(), triangleList.size(), ctx, pp_base);

	// Emit indices and merge with the previous draw's representative in one
	// pass. Always recover winding using the original polygon before merging.
	int idx = -1;
	const size_t idxSize = ctx.idx.size();
	ctx.idx.resize(idxSize + triangleList.size() * 3);
	for (size_t i = 0; i < triangleList.size(); ++i)
	{
		const IndexTrig& tri = triangleList[i];
		const PolyParam& poly = pp_base[tri.pid];
		const u32 odd = (tri.last - poly.first) & 1;
		const size_t pos = idxSize + i * 3;
		ctx.idx[pos] = tri.last - 2 + odd;
		ctx.idx[pos + 1] = tri.last - 1 - odd;
		ctx.idx[pos + 2] = tri.last;

		if (idx == (int)tri.pid)
			continue;
		if (idx != -1)
		{
			const PolyParam& prev = pp_base[idx];
			if (poly.equivalentIgnoreCullingDirection(prev)
					&& (poly.isp.CullMode < 2 || poly.isp.CullMode == prev.isp.CullMode))
				continue;

			SortedTriangle& last = ctx.sortedTriangles.back();
			last.count = pos - last.first;
		}
		ctx.sortedTriangles.push_back({first + tri.pid, (u32)pos, 0});
		idx = tri.pid;
	}

	if (!triangleList.empty())
	{
		SortedTriangle& last = ctx.sortedTriangles.back();
		last.count = idxSize + triangleList.size() * 3 - last.first;
	}
	else
	{
		// Add a dummy one to signal we're using sorted triangles
		ctx.sortedTriangles.push_back({ (u32)(&pp_base[0] - &ctx.global_param_tr[0]), 0, 0});
	}
	pass.sorted_tr_count = ctx.sortedTriangles.size();

#if PRINT_SORT_STATS
	printf("Reassembled into %d from %d\n", (int)ctx.sortedTriangles.size(), count);
#endif
}

static bool operator<(const PolyParam& left, const PolyParam& right)
{
	return left.zvZ < right.zvZ;
}

void sortPolyParams(std::vector<PolyParam>& polys, int first, int end, rend_context& ctx)
{
	if (end - first <= 1)
		return;

	const PanelSort panels = panelSortForGame(settings.content.gameId);
	const bool ngbc = settings.content.gameId == "NEOGEO_BATTLE_COLISEUM";
	const bool sprites = ngbc && overlappingSprites(&polys[first], end - first, ctx);
	PolyParam * const pp_end = polys.data() + end;

	for (PolyParam *pp = &polys[first]; pp != pp_end; pp++)
	{
		if (pp->count < 3)
		{
			pp->zvZ = 0;
		}
		else
		{
			Vertex *vtx = &ctx.verts[pp->first];
			Vertex *vtx_end = vtx + pp->count;

			if (pp->isNaomi2())
			{
				glm::mat4 mvMat = glm::make_mat4(ctx.matrices[pp->mvMatrix].mat);
				glm::vec3 min{ 1e38f, 1e38f, 1e38f };
				glm::vec3 max{ -1e38f, -1e38f, -1e38f };
				while (vtx != vtx_end)
				{
					glm::vec3 pos{ vtx->x, vtx->y, vtx->z };
					min = glm::min(min, pos);
					max = glm::max(max, pos);
					vtx++;
				}
				glm::vec4 center((min + max) / 2.f, 1);
				glm::vec4 extents(max - glm::vec3(center), 0);
				// transform
				center = mvMat * center;
				glm::vec3 extentX = mvMat * glm::vec4(extents.x, 0, 0, 0);
				glm::vec3 extentY = mvMat * glm::vec4(0, extents.y, 0, 0);
				glm::vec3 extentZ = mvMat * glm::vec4(0, 0, extents.z, 0);
				// new AA extents
				glm::vec3 newExtent = glm::abs(extentX) + glm::abs(extentY) + glm::abs(extentZ);

				min = glm::vec3(center) - newExtent;
				max = glm::vec3(center) + newExtent;

				// project
				pp->zvZ = -1 / std::min(min.z, max.z);
			}
			else
			{
				if (ngbc)
				{
					const float key = ngbcBackdropDepth(*pp, vtx, sprites);
					if (key > 0)
					{
						pp->zvZ = key;
						continue;
					}
				}
				if (panels != PanelSort::None && pp->count <= 6)
				{
					const float key = panelDepth(*pp, vtx, panels);
					if (key > 0)
					{
						pp->zvZ = key;
						continue;
					}
				}
				u32 zv = 0xFFFFFFFF;
				while (vtx != vtx_end)
				{
					zv = std::min(zv, (u32&)vtx->z);
					vtx++;
				}

				pp->zvZ = (f32&)zv;
			}
		}
	}

	std::stable_sort(&polys[first], pp_end);
	if (isCrazyTaxi2(settings.content.gameId))
		orderWalls(&polys[first], end - first, ctx, nullptr);
}

void getRegionTileAddrAndSize(u32& address, u32& size)
{
	address = REGION_BASE;
	const bool type1_tile = ((FPU_PARAM_CFG >> 21) & 1) == 0;
	size = (type1_tile ? 5 : 6) * 4;
	bool empty_first_region = true;
	for (int i = type1_tile ? 4 : 5; i > 0; i--)
		if ((pvr_read32p<u32>(address + i * 4) & 0x80000000) == 0)
		{
			empty_first_region = false;
			break;
		}
	if (empty_first_region)
		address += size;
	RegionArrayTile tile;
	tile.full = pvr_read32p<u32>(address);
	if (tile.PreSort)
		// Windows CE weirdness
		size = 6 * 4;
}

int getTAContextAddresses(u32 *addresses)
{
	u32 addr;
	u32 tile_size;
	getRegionTileAddrAndSize(addr, tile_size);

	RegionArrayTile tile;
	tile.full = pvr_read32p<u32>(addr);
	u32 x = tile.X;
	u32 y = tile.Y;
	u32 count = 0;
	do {
		tile.full = pvr_read32p<u32>(addr);
		if (tile.X != x || tile.Y != y)
			break;
		// Try the opaque pointer
		u32 opbAddr = pvr_read32p<u32>(addr + 4);
		if (opbAddr & 0x80000000)
		{
			// Try the translucent pointer
			opbAddr = pvr_read32p<u32>(addr + 12);
			if (opbAddr & 0x80000000)
			{
				// Try the punch-through pointer
				if (tile_size >= 24)
					opbAddr = pvr_read32p<u32>(addr + 20);
				if (opbAddr & 0x80000000)
				{
					INFO_LOG(PVR, "Can't find any non-null OPB for pass %d", count);
					break;
				}
			}
		}
		addresses[count++] = pvr_read32p<u32>(opbAddr);
		addr += tile_size;
	} while (!tile.LastRegion && count < MAX_PASSES);

	return count;
}

void fix_texture_bleeding(const std::vector<PolyParam>& polys, int first, int end, rend_context& ctx)
{
	auto pp_end = polys.begin() + end;
	for (auto pp = polys.begin() + first; pp != pp_end; ++pp)
	{
		if (!pp->pcw.Texture || pp->count < 3 || pp->isNaomi2())
			continue;
		// Find polygons that are facing the camera (constant z)
		// and only use 0 and 1 for U and V (some tolerance around 1 for SA2)
		// then apply a half-pixel correction on U and V.
		const u32 last = pp->first + pp->count;
		bool need_fixing = true;
		float z = 0.f;
		for (u32 idx = pp->first; idx < last && need_fixing; idx++)
		{
			Vertex& vtx = ctx.verts[idx];

			if (vtx.u != 0.f && (vtx.u <= 0.995f || vtx.u > 1.f))
				need_fixing = false;
			else if (vtx.v != 0.f && (vtx.v <= 0.995f || vtx.v > 1.f))
				need_fixing = false;
			else if (idx == pp->first)
				z = vtx.z;
			else if (z != vtx.z)
				need_fixing = false;
		}
		if (!need_fixing)
			continue;
		u32 tex_width = 8 << pp->tsp.TexU;
		u32 tex_height = 8 << pp->tsp.TexV;
		for (u32 idx = pp->first; idx < last; idx++)
		{
			Vertex& vtx = ctx.verts[idx];
			if (vtx.u > 0.995f)
				vtx.u = 1.f;
			vtx.u = (0.5f + vtx.u * (tex_width - 1)) / tex_width;
			if (vtx.v > 0.995f)
				vtx.v = 1.f;
			vtx.v = (0.5f + vtx.v * (tex_height - 1)) / tex_height;
		}
	}
}

//
// Translucent regroup (config::TranslucentRegroup): before the translucent index is made, a polygon moves back to join
// an earlier group drawn the same way when it shares no pixel with any polygon it passes, and the index builder then
// draws each group as one. Every pixel still gets its polygons in their order, and each polygon is drawn from the same
// vertices in the same order, so the picture is the same:
// - What a polygon covers is bounded by the screen box of its vertices (the vertex shader keeps w at 1 without native
//   depth interpolation, and a pixel is drawn when its centre is inside a triangle); boxes count as apart only with a
//   pixel between them.
// - The index builder merges a culled polygon into a neighbour of the other cull direction by turning its strip around
//   (a repeated vertex), which moves the edge ties between its own triangles. So what moves is a run of polygons the
//   index builder would merge anyway (a unit, its turns kept); it joins only a group whose first polygon has its first
//   polygon's cull mode, and the index builder then merges along the groups rather than by adjacency.
// - Naomi 2 polygons, whose vertices are transformed later, are never passed.
// A group's box is the union of its polygons', so passing it is checked against all of them at once.
//
// whether makePrimRestartIndex puts an index down for the polygon (its loop, without the indices)
static bool pushesIndex(const PolyParam& pp, const rend_context& ctx)
{
	for (u32 i = 0; i < pp.count; i++)
	{
		if (pp.isNaomi2() || !is_vertex_inf(ctx.verts[pp.first + i]))
			return true;
		while (i < pp.count - 1)
		{
			if (!is_vertex_inf(ctx.verts[pp.first + i + 1]))
			{
				if (pp.count - (i + 1) < 3)
					i = pp.count - 1;
				break;
			}
			i++;
		}
	}
	return false;
}

static std::vector<u8> regroupJoins;	// for each polygon from first: merged into the polygon before it

const u8 *regroupTranslucent(std::vector<PolyParam>& polys, int first, int end, bool baseMerge, const rend_context& ctx)
{
	if (end - first < 2)
		return nullptr;
	struct Box {
		float x0 = 1e38f, y0 = 1e38f, x1 = -1e38f, y1 = -1e38f;
		bool empty() const { return x0 > x1; }
		void add(const Box& b) { x0 = std::min(x0, b.x0); y0 = std::min(y0, b.y0); x1 = std::max(x1, b.x1); y1 = std::max(y1, b.y1); }
		bool near(const Box& b) const {
			constexpr float Margin = 1.f;
			return !empty() && !b.empty() && x0 <= b.x1 + Margin && b.x0 <= x1 + Margin && y0 <= b.y1 + Margin && b.y0 <= y1 + Margin;
		}
	};
	struct Unit { u32 begin, end; Box box; bool barrier; };
	struct Group { u32 head; Box box; bool barrier; };
	constexpr int MaxLookBack = 64;
	static std::vector<Unit> units;
	static std::vector<Group> groups;
	static std::vector<std::pair<u32, u32>> order;	// group, unit
	static std::vector<PolyParam> moved;
	units.clear();
	groups.clear();
	order.clear();

	// the runs makePrimRestartIndex would merge in this order
	for (int i = first; i < end; i++)
	{
		const PolyParam& pp = polys[i];
		Box box;
		if (!pp.isNaomi2())
			for (u32 v = pp.first; v < pp.first + pp.count; v++)
			{
				const Vertex& vtx = ctx.verts[v];
				if (is_vertex_inf(vtx))
					continue;
				box.add({ vtx.x, vtx.y, vtx.x, vtx.y });
			}
		// (a run of Naomi 2 polygons is merged as any other, and stays where it is)
		if (baseMerge && !units.empty() && pp.equivalentIgnoreCullingDirection(polys[units.back().begin])
				&& pushesIndex(polys[units.back().begin], ctx))
		{
			units.back().end = i + 1;
			units.back().box.add(box);
		}
		else
			units.push_back({ (u32)i, (u32)i + 1, box, pp.isNaomi2() });
	}
	bool movedAny = false;
	for (u32 u = 0; u < units.size(); u++)
	{
		const Unit& unit = units[u];
		const PolyParam& head = polys[unit.begin];
		int target = -1;
		if (!unit.barrier)
			for (int g = (int)groups.size() - 1, n = 0; g >= 0 && n < MaxLookBack; g--, n++)
			{
				const Group& gr = groups[g];
				if (gr.barrier)
					break;
				const PolyParam& gh = polys[gr.head];
				if (gh.equivalentIgnoreCullingDirection(head) && (head.isp.CullMode < 2 || gh.isp.CullMode == head.isp.CullMode))
				{
					target = g;
					break;
				}
				if (gr.box.near(unit.box))
					break;
			}
		if (target == -1)
		{
			groups.push_back({ unit.begin, unit.box, unit.barrier });
			target = (int)groups.size() - 1;
		}
		else
		{
			if (target != (int)groups.size() - 1)
				movedAny = true;
			groups[target].box.add(unit.box);
		}
		order.emplace_back((u32)target, u);
	}
	if (!movedAny && !baseMerge)
		return nullptr;
	std::stable_sort(order.begin(), order.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
	moved.clear();
	regroupJoins.clear();
	u32 lastGroup = ~0u;
	for (const auto& [g, u] : order)
	{
		for (u32 i = units[u].begin; i < units[u].end; i++)
		{
			regroupJoins.push_back(g == lastGroup ? 1 : 0);
			lastGroup = g;
			moved.push_back(polys[i]);
		}
	}
	if (movedAny)
		std::copy(moved.begin(), moved.end(), polys.begin() + first);
	return regroupJoins.data();
}

//
// Create the vertex index, eliminating invalid vertices and merging strips when possible.
// Use primitive restart when merging strips. With joins (regroupTranslucent), merged where they say, not by adjacency.
//
void makePrimRestartIndex(std::vector<PolyParam>& polys, int first, int end, bool merge, rend_context& ctx, const u8 *joins)
{
	if (first >= end)
		return;
	PolyParam *const begin = polys.data() + first;
	const PolyParam *const end_poly = polys.data() + end;

	// Each input contributes at most two indices: a vertex and its possible
	// parity duplicate, or a skipped vertex paying for an internal restart.
	// Allow one more restart per strip (even an empty one) for merging.
	size_t limit = ctx.idx.size() + (end - first);
	for (const PolyParam *p = begin; p != end_poly; ++p)
		limit += size_t(p->count) * 2;
	const size_t start = ctx.idx.size();
	ctx.idx.resize(limit);
	u32 *const base = ctx.idx.data();
	u32 *out = base + start;
	PolyParam *last_poly = nullptr;
	for (PolyParam *poly = begin; poly != end_poly; ++poly)
	{
		bool duplicate = false;
		const u32 firstVertex = poly->first;
		const u32 count = poly->count;
		if (last_poly != nullptr && last_poly->count != 0
				&& (joins != nullptr ? joins[poly - begin] != 0 : merge && poly->equivalentIgnoreCullingDirection(*last_poly)))
		{
			*out++ = ~0u;
			duplicate = poly->isp.CullMode >= 2 && poly->isp.CullMode != last_poly->isp.CullMode;
			poly->count = 0;
		}
		else
		{
			last_poly = poly;
			poly->first = out - base;
		}

		// Emit contiguous runs. Only the first vertex of a run can be duplicated.
		const bool check = !poly->isNaomi2();
		const Vertex *verts = ctx.verts.data();
		u32 i = 0;
		while (i < count)
		{
			if (check && is_vertex_inf(verts[firstVertex + i]))
			{
				const bool hadVertex = i != 0;
				do {
					++i;
				} while (i < count && is_vertex_inf(verts[firstVertex + i]));
				if (count - i < 3)
					break;
				if (hadVertex)
					*out++ = ~0u;
				duplicate |= (i & 1) && poly->isp.CullMode >= 2;
			}
			if (duplicate)
			{
				*out++ = firstVertex + i;
				duplicate = false;
			}
			do {
				*out++ = firstVertex + i;
				++i;
			} while (i < count && (!check || !is_vertex_inf(verts[firstVertex + i])));
		}
		last_poly->count = (out - base) - last_poly->first;
	}
	ctx.idx.resize(out - base);
}

//
// Create the vertex index, eliminating invalid vertices and merging strips when possible.
// Use degenerate triangles to link strips.
//
void makeIndex(std::vector<PolyParam>& polys, int first, int end, bool merge, rend_context& ctx)
{
	if (first >= (int)polys.size())
		return;
	PolyParam *last_poly = nullptr;
	const PolyParam *end_poly = polys.data() + end;
	bool cullingReversed = false;
	for (PolyParam *poly = &polys[first]; poly != end_poly; poly++)
	{
		int first_index;
		bool dupe_next_vtx = false;
		if (merge
				&& last_poly != nullptr
				&& last_poly->count != 0
				&& poly->equivalentIgnoreCullingDirection(*last_poly))
		{
			const u32 last_vtx = ctx.idx[last_poly->first + last_poly->count - 1];
			ctx.idx.push_back(last_vtx);
			if (poly->isp.CullMode < 2 || poly->isp.CullMode == last_poly->isp.CullMode)
			{
				if (cullingReversed)
					ctx.idx.push_back(last_vtx);
				cullingReversed = false;
			}
			else
			{
				if (!cullingReversed)
					ctx.idx.push_back(last_vtx);
				cullingReversed = true;
			}
			dupe_next_vtx = true;
			first_index = last_poly->first;
		}
		else
		{
			last_poly = poly;
			first_index = ctx.idx.size();
			cullingReversed = false;
		}
		int last_good_vtx = -1;
		for (u32 i = 0; i < poly->count; i++)
		{
			const Vertex& vtx = ctx.verts[poly->first + i];
			if (!poly->isNaomi2() && is_vertex_inf(vtx))
			{
				while (i < poly->count - 1)
				{
					const Vertex& next_vtx = ctx.verts[poly->first + i + 1];
					if (!is_vertex_inf(next_vtx))
					{
						// repeat last and next vertices to link strips
						if (last_good_vtx >= 0)
						{
							verify(!dupe_next_vtx);
							ctx.idx.push_back(last_good_vtx);
							dupe_next_vtx = true;
						}
						break;
					}
					i++;
				}
			}
			else
			{
				last_good_vtx = poly->first + i;
				if (dupe_next_vtx)
				{
					ctx.idx.push_back(last_good_vtx);
					dupe_next_vtx = false;
				}
				const u32 count = ctx.idx.size() - first_index;
				if (((i ^ count) & 1) ^ cullingReversed)
					ctx.idx.push_back(last_good_vtx);
				ctx.idx.push_back(last_good_vtx);
			}
		}
		if (last_poly == poly)
		{
			poly->first = first_index;
			poly->count = ctx.idx.size() - first_index;
		}
		else
		{
			last_poly->count = ctx.idx.size() - last_poly->first;
			poly->count = 0;
		}
	}
}

