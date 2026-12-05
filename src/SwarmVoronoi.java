import javax.swing.*;
import java.awt.*;

public class SwarmVoronoi extends JFrame {

    public SwarmVoronoi() {
        super("Распределённое управление роем (разбиение Вороного)");
        SwarmSim sim = new SwarmSim(960, 720);
        SimPanel panel = new SimPanel(sim);

        JPanel bar = new JPanel(new FlowLayout(FlowLayout.LEFT, 8, 4));
        JButton reset = new JButton("Сброс");
        reset.addActionListener(e -> { sim.reset(); panel.repaint(); });
        JButton add = new JButton("+ робот");
        add.addActionListener(e -> sim.addRobot());
        JButton rem = new JButton("− робот");
        rem.addActionListener(e -> sim.removeRobot());

        JCheckBox cbCells = new JCheckBox("Ячейки", true);
        cbCells.addActionListener(e -> { panel.showCells = cbCells.isSelected(); panel.repaint(); });
        JCheckBox cbLinks = new JCheckBox("Связи", true);
        cbLinks.addActionListener(e -> { panel.showLinks = cbLinks.isSelected(); panel.repaint(); });

        bar.add(reset);
        bar.add(add);
        bar.add(rem);
        bar.add(cbCells);
        bar.add(cbLinks);

        add(bar, BorderLayout.NORTH);
        add(panel, BorderLayout.CENTER);
        setDefaultCloseOperation(EXIT_ON_CLOSE);
        pack();
        setLocationRelativeTo(null);
        setVisible(true);

        new javax.swing.Timer(16, e -> {
            sim.update(0.016);
            panel.repaint();
        }).start();
    }

    public static void main(String[] args) {
        SwingUtilities.invokeLater(SwarmVoronoi::new);
    }
}