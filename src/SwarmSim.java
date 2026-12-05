import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

public class SwarmSim {
    public static final double R_COM     = 190;
    public static final double D_COL     = 55;
    public static final double SIGMA_COL = 1.70;
    public static final double SIGMA_REP = 1.15;
    public static final double D_MIRR    = 130;
    public static final double D_AMAX    = 90;
    public static final double LAMBDA_A  = 0.85;
    public static final double D_RMAX    = 70;
    public static final double LAMBDA_R  = 0.90;
    public static final double D_VRES    = 6;
    public static final double V_MAX     = 75;
    public static final double K_P       = 2.5;

    public final int W, H;
    public Vec2 target = new Vec2(0, 0);
    public List<Robot> robots = new ArrayList<>();
    public List<Obstacle> obstacles = new ArrayList<>();

    public SwarmSim(int w, int h) {
        W = w;
        H = h;
        reset();
    }

    public void reset() {
        robots.clear();
        obstacles.clear();
        for (int i = 0; i < 8; i++) {
            double a = 2 * Math.PI * i / 8;
            Robot r = new Robot();
            r.p = new Vec2(260 + 75 * Math.cos(a), 360 + 75 * Math.sin(a));
            robots.add(r);
        }
        obstacles.add(new Obstacle(new Vec2(520, 230), 45));
        obstacles.add(new Obstacle(new Vec2(560, 505), 55));
        target = new Vec2(810, 360);
    }

    public void addRobot() {
        if (robots.size() >= 24) return;
        Robot r = new Robot();
        double a = Math.random() * 2 * Math.PI;
        r.p = new Vec2(260 + 110 * Math.cos(a), 360 + 110 * Math.sin(a));
        robots.add(r);
    }

    public void removeRobot() {
        if (!robots.isEmpty()) robots.remove(robots.size() - 1);
    }

    public void update(double dt) {
        int n = robots.size();
        if (n == 0) return;

        List<List<Integer>> nbrs = new ArrayList<>();
        for (int i = 0; i < n; i++) {
            List<Integer> l = new ArrayList<>();
            Vec2 pi = robots.get(i).p;
            for (int j = 0; j < n; j++) {
                if (i == j) continue;
                if (pi.dist(robots.get(j).p) <= R_COM) l.add(j);
            }
            nbrs.add(l);
        }

        for (int i = 0; i < n; i++) computeCell(robots.get(i), nbrs.get(i));
        for (Robot r : robots) computeAttraction(r);
        for (int i = 0; i < n; i++) computeRepulsion(robots.get(i), nbrs.get(i));
        for (Robot r : robots) r.ref = r.attr.mul(r.beta).add(r.rep.mul(1 - r.beta));

        for (Robot r : robots) {
            Vec2 toRef = r.ref.sub(r.p);
            double d = toRef.len();
            double vmax = r.collisionRisk ? V_MAX * 0.5 : V_MAX;
            double sp = Math.min(vmax, K_P * d);
            if (d > 1e-9) {
                r.v = toRef.mul(sp / d);
                r.p = r.p.add(r.v.mul(dt));
            } else {
                r.v = new Vec2(0, 0);
            }
            r.p = new Vec2(GeometryUtils.clamp(r.p.x, 12, W - 12),
                    GeometryUtils.clamp(r.p.y, 12, H - 12));
        }
    }

    private void computeCell(Robot r, List<Integer> nbrs) {
        Vec2 p = r.p;
        r.mirrors.clear();
        r.spacers.clear();

        double S = 3 * D_MIRR + 500;
        List<Vec2> poly = new ArrayList<>(Arrays.asList(
                new Vec2(p.x - S, p.y - S), new Vec2(p.x + S, p.y - S),
                new Vec2(p.x + S, p.y + S), new Vec2(p.x - S, p.y + S)));

        for (int j : nbrs) {
            Vec2 q = robots.get(j).p;
            double d = p.dist(q);
            if (d < 1e-6) continue;
            Vec2 u = q.sub(p).norm();

            double off;
            boolean spacerActive = d < SIGMA_COL * D_COL;
            if (d >= SIGMA_COL * D_COL) {
                off = d / 2;
            } else if (d <= D_COL) {
                off = D_VRES;
            } else {
                double t = (d - D_COL) / (SIGMA_COL * D_COL - D_COL);
                off = D_VRES + t * (SIGMA_COL * D_COL / 2 - D_VRES);
            }
            poly = GeometryUtils.clip(poly, p, u, off);

            if (spacerActive) {
                r.spacers.add(new Vec2[]{ p.add(u.mul(off)), q.sub(u.mul(off)) });
            }
        }

        List<Vec2> npts = new ArrayList<>();
        for (int j : nbrs) npts.add(robots.get(j).p);

        if (npts.isEmpty()) {
            for (int k = 0; k < 6; k++) {
                double a = k * Math.PI / 3.0;
                Vec2 u = new Vec2(Math.cos(a), Math.sin(a));
                r.mirrors.add(p.add(u.mul(D_MIRR)));
                poly = GeometryUtils.clip(poly, p, u, D_MIRR / 2);
            }
        } else if (!GeometryUtils.insideHull(p, npts)) {
            for (Vec2 q : npts) {
                Vec2 u = q.sub(p).norm();
                Vec2 m = p.sub(u.mul(D_MIRR));
                r.mirrors.add(m);
                poly = GeometryUtils.clip(poly, p, u.mul(-1), D_MIRR / 2);
            }
        }
        r.cell = poly;
    }

    private void computeAttraction(Robot r) {
        Vec2 p = r.p;
        Vec2 dv = target.sub(p);
        double distT = dv.len();
        if (distT < 1e-6) { r.attr = target; return; }

        Vec2 aim = dv.mul(1.0 / distT);

        boolean blocked = false;
        Vec2 aim2 = aim;
        double bestDist = Double.MAX_VALUE;
        for (Obstacle o : obstacles) {
            Vec2 c = o.c.sub(p);
            double dist = c.len();
            if (dist < 1e-6) continue;
            double alpha = Math.asin(Math.min(1.0, o.r / dist));
            double cosphi = c.norm().dot(aim);
            double phi = Math.acos(Math.max(-1, Math.min(1, cosphi)));
            if (phi < alpha && dist < bestDist) {
                blocked = true;
                bestDist = dist;
                double ang = alpha + 0.25;
                Vec2 cn = c.norm();
                Vec2 t1 = GeometryUtils.rot(cn, ang), t2 = GeometryUtils.rot(cn, -ang);
                aim2 = (t1.dot(aim) > t2.dot(aim)) ? t1 : t2;
            }
        }

        Vec2 dirUse = blocked ? aim2 : aim;
        double tHit = GeometryUtils.rayPolygonHit(p, dirUse, r.cell);

        if (!blocked && distT <= tHit) {
            r.attr = target;
        } else {
            double dA = Math.min(D_AMAX, LAMBDA_A * tHit);
            r.attr = p.add(dirUse.mul(dA));
        }
    }

    private void computeRepulsion(Robot r, List<Integer> nbrs) {
        Vec2 p = r.p;
        List<Vec2> pts = new ArrayList<>();
        double dmin = Double.MAX_VALUE;

        for (int j : nbrs) {
            Vec2 q = robots.get(j).p;
            double d = p.dist(q);
            if (d < 1e-6) continue;
            dmin = Math.min(dmin, d);

            if (d < SIGMA_REP * D_COL) {
                Vec2 u = q.sub(p).norm();
                double t = GeometryUtils.rayPolygonHit(p, u.mul(-1), r.cell);
                double dr = Math.min(D_RMAX, LAMBDA_R * t);
                pts.add(p.add(u.mul(-1).mul(dr)));
            }
        }

        r.collisionRisk = dmin < SIGMA_COL * D_COL;

        if (pts.isEmpty()) {
            r.rep = p;
            r.beta = 1.0;
            return;
        }

        Vec2 s = new Vec2(0, 0);
        for (Vec2 q : pts) s = s.add(q);
        r.rep = s.mul(1.0 / pts.size());

        double t = (dmin - SIGMA_REP * D_COL) / (SIGMA_COL * D_COL - SIGMA_REP * D_COL);
        t = GeometryUtils.clamp(t, 0, 1);
        r.beta = 0.15 + 0.85 * t;
    }
}