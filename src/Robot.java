import java.util.ArrayList;
import java.util.List;

public class Robot {
    public Vec2 p = new Vec2(0, 0);
    public Vec2 v = new Vec2(0, 0);
    public Vec2 attr = new Vec2(0, 0);
    public Vec2 rep  = new Vec2(0, 0);
    public Vec2 ref  = new Vec2(0, 0);
    public List<Vec2> cell = new ArrayList<>();
    public List<Vec2> mirrors = new ArrayList<>();
    public List<Vec2[]> spacers = new ArrayList<>();
    public double beta = 1.0;
    public boolean collisionRisk = false;
}