// Fast 2-Layer (F.Cu / B.Cu) Double-Sided A* PCB Router on 0.10 mm grid.
// Supports F.Cu SMD (mode=0), B.Cu SMD (mode=1), and THT (mode=2) pads,
// configurable board W_mm x H_mm, 45-deg traces, and SMD GND -> In1.Cu via fanout.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <queue>
#include <tuple>
#include <vector>

static constexpr double RES = 0.10;
static constexpr int NLAYERS = 3; // 0=F.Cu, 1=B.Cu, 2=In2.Cu (In1.Cu stays 100% solid GND)
static int W = 840, H = 420, NCELLS = NLAYERS * 840 * 420;

struct Pad {
    int net_id;
    double x, y, hx, hy;
    int mode; // 0=F.Cu SMD, 1=B.Cu SMD, 2=THT (all layers)
    int gx, gy;
};

struct NetInfo {
    int id, priority;
    double width_mm;
    std::vector<int> pad_indices;
};

static inline int idx3(int l, int x, int y) { return (l * H + y) * W + x; }

static std::vector<int16_t> pad_owner, trk_owner;
static std::vector<int32_t> dist_arr, parent_arr, visit_stamp;
static int32_t cur_stamp = 0;

struct SegOut { int net_id, layer; double x1, y1, x2, y2, w; };
struct ViaOut { int net_id; double x, y; };

static bool cell_ok(int l, int x, int y, int net_id, int rad) {
    if (x < 4 || x >= W - 4 || y < 4 || y >= H - 4) return false;
    for (int dy = -rad; dy <= rad; ++dy) {
        int yy = y + dy;
        for (int dx = -rad; dx <= rad; ++dx) {
            if (dx * dx + dy * dy > rad * rad + 1) continue;
            int id = idx3(l, x + dx, yy);
            int16_t po = pad_owner[id], to = trk_owner[id];
            if ((po != 0 && po != net_id) || (to != 0 && to != net_id)) return false;
        }
    }
    return true;
}

static bool via_ok(int x, int y, int net_id, int vrad) {
    return cell_ok(0, x, y, net_id, vrad) && cell_ok(1, x, y, net_id, vrad) && cell_ok(2, x, y, net_id, vrad);
}

static void mark_track_cell(int l, int x, int y, int net_id, int rad) {
    for (int dy = -rad; dy <= rad; ++dy) {
        int yy = y + dy;
        if (yy < 0 || yy >= H) continue;
        for (int dx = -rad; dx <= rad; ++dx) {
            if (dx * dx + dy * dy > rad * rad + 1) continue;
            int xx = x + dx;
            if (xx < 0 || xx >= W) continue;
            trk_owner[idx3(l, xx, yy)] = static_cast<int16_t>(net_id);
        }
    }
}

static inline bool pad_on_layer(const Pad &p, int l) {
    return p.mode == 2 || p.mode == l;
}

int main() {
    std::ios::sync_with_stdio(false);
    std::cin.tie(nullptr);

    double w_mm = 84.0, h_mm = 42.0;
    int num_pads = 0, num_nets = 0;
    if (!(std::cin >> w_mm >> h_mm >> num_pads >> num_nets)) return 1;
    W = (int)std::lround(w_mm / RES);
    H = (int)std::lround(h_mm / RES);
    NCELLS = NLAYERS * W * H;
    pad_owner.assign(NCELLS, 0);
    trk_owner.assign(NCELLS, 0);
    dist_arr.assign(NCELLS, 0);
    parent_arr.assign(NCELLS, -1);
    visit_stamp.assign(NCELLS, 0);

    std::vector<Pad> pads(num_pads);
    for (int i = 0; i < num_pads; ++i) {
        std::cin >> pads[i].net_id >> pads[i].x >> pads[i].y >> pads[i].hx >> pads[i].hy >> pads[i].mode;
        pads[i].gx = std::clamp((int)std::lround(pads[i].x / RES), 4, W - 5);
        pads[i].gy = std::clamp((int)std::lround(pads[i].y / RES), 4, H - 5);
        double clr = 0.0;
        int x0 = std::max(0, (int)std::ceil((pads[i].x - pads[i].hx - clr) / RES));
        int x1 = std::min(W - 1, (int)std::floor((pads[i].x + pads[i].hx + clr) / RES));
        int y0 = std::max(0, (int)std::ceil((pads[i].y - pads[i].hy - clr) / RES));
        int y1 = std::min(H - 1, (int)std::floor((pads[i].y + pads[i].hy + clr) / RES));
        int16_t own = pads[i].net_id > 0 ? static_cast<int16_t>(pads[i].net_id) : static_cast<int16_t>(-1);
        for (int l = 0; l < NLAYERS; ++l) {
            if (!pad_on_layer(pads[i], l)) continue;
            for (int y = y0; y <= y1; ++y)
                for (int x = x0; x <= x1; ++x)
                    if (pad_owner[idx3(l, x, y)] == 0 || pad_owner[idx3(l, x, y)] == own)
                        pad_owner[idx3(l, x, y)] = own;
            pad_owner[idx3(l, pads[i].gx, pads[i].gy)] = own;
        }
    }

    int gnd_net_id = 0;
    std::cin >> gnd_net_id;

    std::vector<NetInfo> nets(num_nets);
    for (int i = 0; i < num_nets; ++i) {
        int cnt = 0;
        std::cin >> nets[i].id >> nets[i].priority >> nets[i].width_mm >> cnt;
        nets[i].pad_indices.resize(cnt);
        for (int j = 0; j < cnt; ++j) std::cin >> nets[i].pad_indices[j];
    }
    std::sort(nets.begin(), nets.end(), [](const NetInfo &a, const NetInfo &b) {
        if (a.priority != b.priority) return a.priority < b.priority;
        return a.pad_indices.size() < b.pad_indices.size();
    });

    std::vector<SegOut> segs;
    std::vector<ViaOut> vias;
    int routed_pairs = 0, failed_pairs = 0;
    const int DX[8] = {1, -1, 0, 0, 1, 1, -1, -1};
    const int DY[8] = {0, 0, 1, -1, 1, -1, 1, -1};

    for (const auto &net : nets) {
        if (net.pad_indices.size() < 2) continue;
        int trad = (net.width_mm >= 0.30) ? 2 : 1;

        int m = (int)net.pad_indices.size();
        std::vector<bool> in_tree(m, false);
        in_tree[0] = true;
        std::vector<std::pair<int, int>> edges;
        for (int step = 1; step < m; ++step) {
            double best = 1e18;
            int bu = -1, bv = -1;
            for (int u = 0; u < m; ++u) if (in_tree[u]) {
                const auto &pu = pads[net.pad_indices[u]];
                for (int v = 0; v < m; ++v) if (!in_tree[v]) {
                    const auto &pv = pads[net.pad_indices[v]];
                    double d = std::hypot(pu.x - pv.x, pu.y - pv.y);
                    if (d < best) { best = d; bu = u; bv = v; }
                }
            }
            in_tree[bv] = true;
            edges.push_back({net.pad_indices[bu], net.pad_indices[bv]});
        }

        for (auto [u_idx, v_idx] : edges) {
            const Pad &ps = pads[u_idx], &pt = pads[v_idx];
            bool ok = false;
            for (int attempt = 0; attempt < 4 && !ok; ++attempt) {
                int r_use = (attempt == 0) ? trad : ((attempt < 3) ? 1 : 0);
                int vrad = (attempt < 2) ? 3 : ((attempt == 2) ? 2 : 1);
                double w_use = (attempt == 0) ? net.width_mm : ((attempt == 1) ? 0.16 : ((attempt == 2) ? 0.14 : 0.12));
                int near_win = (attempt >= 2) ? 16 : 9;
                ++cur_stamp;

                using PQItem = std::pair<int32_t, int32_t>;
                std::priority_queue<PQItem, std::vector<PQItem>, std::greater<PQItem>> pq;
                for (int l = 0; l < NLAYERS; ++l) {
                    if (!pad_on_layer(ps, l)) continue;
                    int s = idx3(l, ps.gx, ps.gy);
                    visit_stamp[s] = cur_stamp; dist_arr[s] = 0; parent_arr[s] = -1;
                    pq.push({0, s});
                }

                int goal_cell = -1;
                while (!pq.empty()) {
                    auto [f, cur] = pq.top(); pq.pop();
                    int l = cur / (W * H), rem = cur % (W * H), y = rem / W, x = rem % W;
                    if (x == pt.gx && y == pt.gy && pad_on_layer(pt, l)) { goal_cell = cur; break; }
                    int32_t gcur = dist_arr[cur];
                    if (f > gcur + (std::abs(x - pt.gx) + std::abs(y - pt.gy)) * 12 + 5000) continue;

                    for (int d = 0; d < 8; ++d) {
                        int nx = x + DX[d], ny = y + DY[d];
                        if (nx < 4 || nx >= W - 4 || ny < 4 || ny >= H - 4) continue;
                        int nid = idx3(l, nx, ny);
                        bool is_near = (std::abs(nx - pt.gx) <= near_win && std::abs(ny - pt.gy) <= near_win) ||
                                       (std::abs(nx - ps.gx) <= near_win && std::abs(ny - ps.gy) <= near_win);
                        if (is_near) {
                            int16_t po = pad_owner[nid], to = trk_owner[nid];
                            if ((po != 0 && po != net.id) || (to != 0 && to != net.id)) continue;
                        } else if (!cell_ok(l, nx, ny, net.id, r_use)) continue;

                        int step_c = (d < 4) ? 10 : 14;
                        if (l == 0 && (d == 2 || d == 3)) step_c += 3;
                        if (l == 1 && (d == 0 || d == 1)) step_c += 3;
                        if (l == 2) step_c += 2;
                        if (trk_owner[nid] == net.id) step_c = 2;
                        int32_t ng = gcur + step_c;
                        if (visit_stamp[nid] != cur_stamp || ng < dist_arr[nid]) {
                            visit_stamp[nid] = cur_stamp; dist_arr[nid] = ng; parent_arr[nid] = cur;
                            pq.push({ng + (std::abs(nx - pt.gx) + std::abs(ny - pt.gy)) * 10, nid});
                        }
                    }

                    if (via_ok(x, y, net.id, vrad)) {
                        for (int nl = 0; nl < NLAYERS; ++nl) {
                            if (nl == l) continue;
                            int nid = idx3(nl, x, y);
                            int32_t ng = gcur + ((nl == 2) ? 90 : 70);
                            if (visit_stamp[nid] != cur_stamp || ng < dist_arr[nid]) {
                                visit_stamp[nid] = cur_stamp; dist_arr[nid] = ng; parent_arr[nid] = cur;
                                pq.push({ng + (std::abs(x - pt.gx) + std::abs(y - pt.gy)) * 10, nid});
                            }
                        }
                    }
                }

                if (goal_cell != -1) {
                    ok = true; ++routed_pairs;
                    std::vector<std::tuple<int, int, int>> path;
                    for (int c = goal_cell; c != -1; c = parent_arr[c]) {
                        int l = c / (W * H), rem = c % (W * H);
                        path.push_back({l, rem % W, rem / W});
                    }
                    std::reverse(path.begin(), path.end());
                    for (size_t k = 0; k < path.size(); ++k) {
                        auto [l, x, y] = path[k];
                        bool np = (std::abs(x - ps.gx) <= 8 && std::abs(y - ps.gy) <= 8) ||
                                  (std::abs(x - pt.gx) <= 8 && std::abs(y - pt.gy) <= 8);
                        mark_track_cell(l, x, y, net.id, np ? 0 : r_use);
                        if (k > 0 && std::get<0>(path[k - 1]) != l) {
                            for (int vl = 0; vl < NLAYERS; ++vl)
                                mark_track_cell(vl, x, y, net.id, vrad);
                            vias.push_back({net.id, x * RES, y * RES});
                        }
                    }
                    auto emit = [&](int l, double x1, double y1, double x2, double y2) {
                        if (std::hypot(x2 - x1, y2 - y1) > 0.005)
                            segs.push_back({net.id, l, x1, y1, x2, y2, w_use});
                    };
                    if (!path.empty()) {
                        auto [l0, x0, y0] = path.front();
                        emit(l0, ps.x, ps.y, x0 * RES, y0 * RES);
                        size_t rs = 0;
                        for (size_t k = 1; k < path.size(); ++k) {
                            auto [lp, xp, yp] = path[k - 1];
                            auto [lc, xc, yc] = path[k];
                            if (lc != lp) {
                                auto [ls, xs, ys] = path[rs];
                                emit(ls, xs * RES, ys * RES, xp * RES, yp * RES);
                                rs = k;
                            } else if (k + 1 < path.size()) {
                                auto [ln, xn, yn] = path[k + 1];
                                if (ln != lc || (xc - xp) != (xn - xc) || (yc - yp) != (yn - yc)) {
                                    auto [ls, xs, ys] = path[rs];
                                    emit(ls, xs * RES, ys * RES, xc * RES, yc * RES);
                                    rs = k;
                                }
                            } else {
                                auto [ls, xs, ys] = path[rs];
                                emit(ls, xs * RES, ys * RES, xc * RES, yc * RES);
                            }
                        }
                        auto [le, xe, ye] = path.back();
                        emit(le, xe * RES, ye * RES, pt.x, pt.y);
                    }
                }
            }
            if (!ok) {
                ++failed_pairs;
                std::cerr << "WARN: unrouted net " << net.id << "\n";
            }
        }
    }

    // Fanout every SMD GND pad (on F.Cu OR B.Cu) directly to nearest In1.Cu via
    if (gnd_net_id > 0) {
        int gnd_fanouts = 0;
        for (const auto &p : pads) {
            if (p.net_id != gnd_net_id || p.mode == 2) continue;
            int pl = p.mode;
            ++cur_stamp;
            std::queue<int> q;
            int s0 = idx3(pl, p.gx, p.gy);
            visit_stamp[s0] = cur_stamp; parent_arr[s0] = -1; q.push(s0);
            int found = -1, steps = 0;
            while (!q.empty() && steps < 4000) {
                int cur = q.front(); q.pop(); ++steps;
                int rem = cur % (W * H), y = rem / W, x = rem % W;
                if (via_ok(x, y, gnd_net_id, 2)) { found = cur; break; }
                for (int d = 0; d < 8; ++d) {
                    int nx = x + DX[d], ny = y + DY[d];
                    if (nx < 4 || nx >= W - 4 || ny < 4 || ny >= H - 4) continue;
                    if (std::abs(nx - p.gx) > 36 || std::abs(ny - p.gy) > 36) continue;
                    int nid = idx3(pl, nx, ny);
                    if (visit_stamp[nid] == cur_stamp) continue;
                    int16_t po = pad_owner[nid], to = trk_owner[nid];
                    if ((po != 0 && po != gnd_net_id) || (to != 0 && to != gnd_net_id)) continue;
                    visit_stamp[nid] = cur_stamp; parent_arr[nid] = cur; q.push(nid);
                }
            }
            if (found != -1) {
                std::vector<std::pair<int, int>> gp;
                for (int c = found; c != -1; c = parent_arr[c]) {
                    int rem = c % (W * H); gp.push_back({rem % W, rem / W});
                }
                std::reverse(gp.begin(), gp.end());
                for (auto [gx, gy] : gp) mark_track_cell(pl, gx, gy, gnd_net_id, 1);
                auto [vx, vy] = gp.back();
                mark_track_cell(0, vx, vy, gnd_net_id, 2);
                mark_track_cell(1, vx, vy, gnd_net_id, 2);
                vias.push_back({gnd_net_id, vx * RES, vy * RES});
                double pxp = p.x, pyp = p.y;
                for (auto [gx, gy] : gp) {
                    double nx = gx * RES, ny = gy * RES;
                    if (std::hypot(nx - pxp, ny - pyp) > 0.005)
                        segs.push_back({gnd_net_id, pl, pxp, pyp, nx, ny, 0.20});
                    pxp = nx; pyp = ny;
                }
                ++gnd_fanouts;
            }
        }
        std::cerr << "INFO: fanned out " << gnd_fanouts << " SMD GND pads (F.Cu+B.Cu) to In1.Cu.\n";
    }

    std::cout << segs.size() << " " << vias.size() << " " << routed_pairs << " " << failed_pairs << "\n";
    for (const auto &s : segs)
        std::cout << "S " << s.net_id << " " << s.layer << " " << s.x1 << " " << s.y1 << " " << s.x2 << " " << s.y2 << " " << s.w << "\n";
    for (const auto &v : vias)
        std::cout << "V " << v.net_id << " " << v.x << " " << v.y << "\n";
    return 0;
}
