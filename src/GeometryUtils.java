import java.util.ArrayList;
import java.util.List;

public final class GeometryUtils {

    private GeometryUtils() {}

    public static List<Vec2> clip(List<Vec2> poly, Vec2 p0, Vec2 nrm, double off) {
        List<Vec2> out = new ArrayList<>();
        int n = poly.size();
        if (n == 0) return out;
        for (int i = 0; i < n; i++) {
            Vec2 a = poly.get(i), b = poly.get((i + 1) % n);
            double da = a.sub(p0).dot(nrm) - off;
            double db = b.sub(p0).dot(nrm) - off;
            if (da <= 0) out.add(a);
            if ((da < 0 && db > 0) || (da > 0 && db < 0)) {
                double t = da / (da - db);
                out.add(a.add(b.sub(a).mul(t)));
            }
        }
        return dedup(out);
    }

    public static List<Vec2> dedup(List<Vec2> poly) {
        List<Vec2> out = new ArrayList<>();
        for (Vec2 q : poly)
            if (out.isEmpty() || out.get(out.size() - 1).dist(q) > 1e-7) out.add(q);
        if (out.size() > 1 && out.get(0).dist(out.get(out.size() - 1)) < 1e-7)
            out.remove(out.size() - 1);
        return out;
    }

    public static double rayPolygonHit(Vec2 o, Vec2 d, List<Vec2> poly) {
        double best = Double.MAX_VALUE;
        int n = poly.size();
        for (int i = 0; i < n; i++) {
            Vec2 a = poly.get(i), b = poly.get((i + 1) % n);
            Vec2 e = b.sub(a);
            double den = d.x * e.y - d.y * e.x;
            if (Math.abs(den) < 1e-12) continue;
            Vec2 ao = a.sub(o);
            double t = (ao.x * e.y - ao.y * e.x) / den;
            double u = (ao.x * d.y - ao.y * d.x) / den;
            if (t > 1e-6 && u >= -1e-9 && u <= 1 + 1e-9) best = Math.min(best, t);
        }
        return best;
    }

    public static Vec2 rot(Vec2 v, double a) {
        double c = Math.cos(a), s = Math.sin(a);
        return new Vec2(v.x * c - v.y * s, v.x * s + v.y * c);
    }

    public static double cross(Vec2 o, Vec2 a, Vec2 b) {
        return (a.x - o.x) * (b.y - o.y) - (a.y - o.y) * (b.x - o.x);
    }

    public static List<Vec2> convexHull(List<Vec2> pts) {
        List<Vec2> p = new ArrayList<>(pts);
        p.sort((a, b) -> a.x != b.x ? Double.compare(a.x, b.x) : Double.compare(a.y, b.y));
        List<Vec2> h = new ArrayList<>();
        if (p.size() < 3) return h;
        for (Vec2 q : p) {
            while (h.size() >= 2 && cross(h.get(h.size() - 2), h.get(h.size() - 1), q) <= 0)
                h.remove(h.size() - 1);
            h.add(q);
        }
        int lower = h.size();
        for (int i = p.size() - 2; i >= 0; i--) {
            Vec2 q = p.get(i);
            while (h.size() > lower && cross(h.get(h.size() - 2), h.get(h.size() - 1), q) <= 0)
                h.remove(h.size() - 1);
            h.add(q);
        }
        h.remove(h.size() - 1);
        return h;
    }

    public static boolean insideHull(Vec2 p, List<Vec2> pts) {
        List<Vec2> h = convexHull(pts);
        if (h.size() < 3) return false;
        int sign = 0;
        for (int i = 0; i < h.size(); i++) {
            Vec2 a = h.get(i), b = h.get((i + 1) % h.size());
            double cr = cross(a, b, p);
            if (Math.abs(cr) < 1e-9) return false;
            int s = cr > 0 ? 1 : -1;
            if (sign == 0) sign = s;
            else if (sign != s) return false;
        }
        return true;
    }

    public static double clamp(double v, double lo, double hi) {
        return v < lo ? lo : (v > hi ? hi : v);
    }
}