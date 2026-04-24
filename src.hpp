#ifndef PPCA_SRC_HPP
#define PPCA_SRC_HPP
#include "math.h"

class Controller {

public:
    Controller(const Vec &_pos_tar, double _v_max, double _r, int _id, Monitor *_monitor) {
        pos_tar = _pos_tar;
        v_max = _v_max;
        r = _r;
        id = _id;
        monitor = _monitor;
    }

    void set_pos_cur(const Vec &_pos_cur) {
        pos_cur = _pos_cur;
    }

    void set_v_cur(const Vec &_v_cur) {
        v_cur = _v_cur;
    }

private:
    int id;
    Vec pos_tar;
    Vec pos_cur;
    Vec v_cur;
    double v_max, r;
    Monitor *monitor;

    // Compute whether candidate velocity causes a collision with another robot
    bool will_collide_with(const Vec &v_candidate, const Vec &other_pos, const Vec &other_v, double other_r) const {
        Vec delta_pos = pos_cur - other_pos;
        Vec delta_v = v_candidate - other_v;
        double project = delta_pos.dot(delta_v);
        if (project >= 0) {
            return false;
        }
        double dv_norm = delta_v.norm();
        if (dv_norm < 1e-12) {
            return false;
        }
        project /= -dv_norm;
        double min_dis_sqr;
        double delta_r = r + other_r;
        if (project < dv_norm * TIME_INTERVAL) {
            min_dis_sqr = delta_pos.norm_sqr() - project * project;
        } else {
            min_dis_sqr = (delta_pos + delta_v * TIME_INTERVAL).norm_sqr();
        }
        return min_dis_sqr <= delta_r * delta_r - EPSILON;
    }

    bool velocity_safe(const Vec &v_candidate) const {
        int n = monitor->get_robot_number();
        for (int j = 0; j < n; ++j) {
            if (j == id) continue;
            Vec op = monitor->get_pos_cur(j);
            Vec ov = monitor->get_v_cur(j); // last step velocity (best available)
            double orr = monitor->get_r(j);
            if (will_collide_with(v_candidate, op, ov, orr)) return false;
        }
        return true;
    }

    Vec limit_speed(const Vec &v) const {
        double sp2 = v.x * v.x + v.y * v.y;
        double vmax2 = v_max * v_max;
        if (sp2 <= vmax2 + 1e-12) return v;
        double sp = std::sqrt(sp2);
        if (sp < 1e-12) return Vec();
        return v * (v_max / sp);
    }

public:

    Vec get_v_next() {
        // If already at target, stop
        Vec to_tar = pos_tar - pos_cur;
        double dist = to_tar.norm();
        if (dist <= EPSILON) return Vec();

        // Desired velocity towards target.
        // If reachable in one step, go exactly to target; else go at v_max.
        double desired_speed = std::min(v_max, dist / TIME_INTERVAL);
        Vec dir = to_tar.normalize();
        Vec v_des = dir * desired_speed;

        // Candidate velocities to try: straight, scaled slows, side-steps, then stop.
        Vec cand[8];
        int ci = 0;
        cand[ci++] = v_des;
        cand[ci++] = v_des * 0.7;
        cand[ci++] = v_des * 0.4;
        cand[ci++] = v_des * 0.2;
        // Perpendicular detours at fractions of v_max
        Vec perp1(-dir.y, dir.x);
        Vec perp2(dir.y, -dir.x);
        cand[ci++] = perp1 * (0.6 * v_max);
        cand[ci++] = perp2 * (0.6 * v_max);
        cand[ci++] = perp1 * (0.3 * v_max);
        cand[ci++] = Vec(); // final fallback: wait

        // Higher ID yields a bit to lower IDs to reduce deadlocks
        double yield_scale = 1.0;
        if (monitor->get_robot_number() > 1 && id > 0) {
            yield_scale = 1.0 - std::min(0.4, 0.05 * id);
            if (yield_scale < 0.6) yield_scale = 0.6;
        }

        for (int k = 0; k < ci; ++k) {
            Vec v_try = limit_speed(cand[k] * yield_scale);
            if (velocity_safe(v_try)) return v_try;
        }

        // As a last resort, move a tiny step away from the closest neighbor
        int n = monitor->get_robot_number();
        double best_d2 = 1e100; int best_j = -1;
        for (int j = 0; j < n; ++j) if (j != id) {
            Vec d = pos_cur - monitor->get_pos_cur(j);
            double d2 = d.norm_sqr();
            if (d2 < best_d2) { best_d2 = d2; best_j = j; }
        }
        if (best_j >= 0) {
            Vec away = (pos_cur - monitor->get_pos_cur(best_j)).normalize() * (0.1 * v_max);
            Vec v_try = limit_speed(away);
            if (velocity_safe(v_try)) return v_try;
        }
        return Vec();
    }
};


/////////////////////////////////
/// You may add any class or struct if needed.
/////////////////////////////////


#endif //PPCA_SRC_HPP

