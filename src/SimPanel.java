import javax.swing.*;
import java.awt.*;
import java.awt.event.*;
import java.awt.geom.*;
import java.util.List;

public class SimPanel extends JPanel implements MouseListener, MouseMotionListener {
    private final SwarmSim sim;
    public boolean showCells = true, showLinks = true;
    private boolean draggingTarget = false;

    public SimPanel(SwarmSim s) {
        sim = s;
        setBackground(new Color(248, 249, 252));
        setPreferredSize(new Dimension(sim.W, sim.H));
        addMouseListener(this);
        addMouseMotionListener(this);
    }

    @Override
    protected void paintComponent(Graphics g0) {
        super.paintComponent(g0);
        Graphics2D g = (Graphics2D) g0;
        g.setRenderingHint(RenderingHints.KEY_ANTIALIASING, RenderingHints.VALUE_ANTIALIAS_ON);
        g.setRenderingHint(RenderingHints.KEY_STROKE_CONTROL, RenderingHints.VALUE_STROKE_PURE);

        g.setColor(new Color(232, 234, 240));
        for (int x = 0; x < getWidth(); x += 40) g.drawLine(x, 0, x, getHeight());
        for (int y = 0; y < getHeight(); y += 40) g.drawLine(0, y, getWidth(), y);

        for (Obstacle o : sim.obstacles) {
            g.setColor(new Color(120, 120, 135, 55));
            g.fill(new Ellipse2D.Double(o.c.x - o.r, o.c.y - o.r, 2 * o.r, 2 * o.r));
            g.setColor(new Color(85, 85, 100));
            g.setStroke(new BasicStroke(2f));
            g.draw(new Ellipse2D.Double(o.c.x - o.r, o.c.y - o.r, 2 * o.r, 2 * o.r));
        }

        if (showLinks) {
            g.setColor(new Color(70, 120, 220, 55));
            g.setStroke(new BasicStroke(1f));
            for (int i = 0; i < sim.robots.size(); i++)
                for (int j = i + 1; j < sim.robots.size(); j++) {
                    Vec2 a = sim.robots.get(i).p, b = sim.robots.get(j).p;
                    if (a.dist(b) <= SwarmSim.R_COM)
                        g.draw(new Line2D.Double(a.x, a.y, b.x, b.y));
                }
        }

        if (showCells) {
            for (Robot r : sim.robots) {
                Path2D path = toPath(r.cell);
                if (path == null) continue;
                g.setColor(new Color(200, 100, 220, 26));
                g.fill(path);
                g.setColor(new Color(195, 85, 215, 180));
                g.setStroke(new BasicStroke(1.6f));
                g.draw(path);
            }
        }

        g.setStroke(new BasicStroke(4.5f, BasicStroke.CAP_ROUND, BasicStroke.JOIN_ROUND));
        g.setColor(new Color(55, 105, 230));
        for (Robot r : sim.robots)
            for (Vec2[] sp : r.spacers)
                g.draw(new Line2D.Double(sp[0].x, sp[0].y, sp[1].x, sp[1].y));

        for (Robot r : sim.robots)
            for (Vec2 m : r.mirrors) {
                g.setColor(new Color(60, 175, 90, 200));
                g.fill(new Ellipse2D.Double(m.x - 4, m.y - 4, 8, 8));
            }

        for (Robot r : sim.robots) {
            g.setStroke(new BasicStroke(1.2f));
            g.setColor(new Color(40, 100, 225, 110));
            g.draw(new Line2D.Double(r.p.x, r.p.y, r.attr.x, r.attr.y));
            g.setColor(new Color(220, 60, 60, 110));
            g.draw(new Line2D.Double(r.p.x, r.p.y, r.rep.x, r.rep.y));

            drawArrow(g, r.p, r.p.add(r.v.mul(0.25)), new Color(30, 70, 200, 160));

            fillCircle(g, r.attr, 4.5, new Color(45, 110, 230));
            fillCircle(g, r.rep,  4.5, new Color(220, 55, 55));
            fillCircle(g, r.ref,  5.5, new Color(35, 170, 90));

            fillCircle(g, r.p, 9, new Color(40, 90, 210));
            g.setColor(Color.WHITE);
            g.setStroke(new BasicStroke(1.6f));
            g.draw(new Ellipse2D.Double(r.p.x - 9, r.p.y - 9, 18, 18));
        }

        g.setColor(new Color(220, 40, 40));
        g.setStroke(new BasicStroke(2.5f));
        g.draw(new Ellipse2D.Double(sim.target.x - 11, sim.target.y - 11, 22, 22));
        g.draw(new Line2D.Double(sim.target.x - 15, sim.target.y, sim.target.x + 15, sim.target.y));
        g.draw(new Line2D.Double(sim.target.x, sim.target.y - 15, sim.target.x, sim.target.y + 15));

        g.setColor(new Color(60, 60, 70));
        g.setFont(new Font("SansSerif", Font.PLAIN, 12));
        g.drawString("N = " + sim.robots.size() + " роботов", 12, getHeight() - 14);
    }

    private void fillCircle(Graphics2D g, Vec2 p, double rad, Color c) {
        g.setColor(c);
        g.fill(new Ellipse2D.Double(p.x - rad, p.y - rad, 2 * rad, 2 * rad));
    }

    private void drawArrow(Graphics2D g, Vec2 a, Vec2 b, Color c) {
        g.setColor(c);
        g.setStroke(new BasicStroke(2f));
        g.draw(new Line2D.Double(a.x, a.y, b.x, b.y));
        double ang = Math.atan2(b.y - a.y, b.x - a.x);
        double L = 7;
        g.draw(new Line2D.Double(b.x, b.y,
                b.x - L * Math.cos(ang - 0.4), b.y - L * Math.sin(ang - 0.4)));
        g.draw(new Line2D.Double(b.x, b.y,
                b.x - L * Math.cos(ang + 0.4), b.y - L * Math.sin(ang + 0.4)));
    }

    private Path2D toPath(List<Vec2> poly) {
        if (poly.size() < 3) return null;
        Path2D.Double p = new Path2D.Double();
        p.moveTo(poly.get(0).x, poly.get(0).y);
        for (int i = 1; i < poly.size(); i++) p.lineTo(poly.get(i).x, poly.get(i).y);
        p.closePath();
        return p;
    }

    public void mousePressed(MouseEvent e) {
        if (SwingUtilities.isRightMouseButton(e)) {
            Obstacle best = null; double bd = 1e9;
            Vec2 m = new Vec2(e.getX(), e.getY());
            for (Obstacle o : sim.obstacles) {
                double d = o.c.dist(m);
                if (d < bd) { bd = d; best = o; }
            }
            if (best != null && bd < 70) sim.obstacles.remove(best);
            return;
        }
        if (new Vec2(e.getX(), e.getY()).dist(sim.target) < 24) { draggingTarget = true; return; }
        sim.obstacles.add(new Obstacle(new Vec2(e.getX(), e.getY()), 30 + Math.random() * 25));
    }

    public void mouseDragged(MouseEvent e) {
        if (draggingTarget) sim.target = new Vec2(e.getX(), e.getY());
    }

    public void mouseReleased(MouseEvent e) { draggingTarget = false; }
    public void mouseClicked(MouseEvent e) {}
    public void mouseMoved(MouseEvent e) {}
    public void mouseEntered(MouseEvent e) {}
    public void mouseExited(MouseEvent e) {}
}