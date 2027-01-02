package org.firstinspires.ftc.teamcode.sim.desktop;

import java.awt.BasicStroke;
import java.awt.BorderLayout;
import java.awt.Color;
import java.awt.Component;
import java.awt.Dimension;
import java.awt.Font;
import java.awt.FontMetrics;
import java.awt.Graphics;
import java.awt.Graphics2D;
import java.awt.GridBagConstraints;
import java.awt.GridBagLayout;
import java.awt.Insets;
import java.awt.RenderingHints;
import java.awt.Shape;
import java.awt.event.FocusAdapter;
import java.awt.event.FocusEvent;
import java.awt.event.MouseAdapter;
import java.awt.event.MouseEvent;
import java.awt.event.WindowAdapter;
import java.awt.event.WindowEvent;
import java.awt.geom.Ellipse2D;
import java.awt.geom.Line2D;
import java.awt.geom.Path2D;
import java.awt.geom.Rectangle2D;
import java.awt.image.BufferedImage;
import java.io.File;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.concurrent.atomic.AtomicReference;

import javax.imageio.ImageIO;
import javax.swing.BorderFactory;
import javax.swing.BoxLayout;
import javax.swing.JButton;
import javax.swing.JCheckBox;
import javax.swing.JComboBox;
import javax.swing.JComponent;
import javax.swing.JFrame;
import javax.swing.JLabel;
import javax.swing.JPanel;
import javax.swing.JScrollPane;
import javax.swing.JTextField;
import javax.swing.SwingUtilities;
import javax.swing.Timer;
import javax.swing.WindowConstants;

/**
 * The Shot Lab's window (docs/SHOT_LAB.md): the field from above with the robot, its aim point and a heat map; the
 * shot from the side and from the audience; the cell's opening seen straight on; and a side panel of controls. It
 * draws a ShotLabView and hands every mouse drag, typed number and button press to a Backend. It knows nothing of
 * the robot code or SimLoop. Its API has no AWT types, so TeamCode's tests (which cannot see java.awt) can open it.
 */
public final class ShotLabWindow {

    /** Field half width inside the walls, inches. MEASURED FROM CAD (as FieldWindow). */
    private static final double FIELD_HALF_IN = 70.674;
    /** The robot drawn as its frame, 16.9 x 13.2 in (MEASURED FROM CAD, AGENTS.md), long side forward. A drawing. */
    private static final double ROBOT_LONG_IN = 16.9, ROBOT_WIDE_IN = 13.2;

    private static final Color GREEN = new Color(40, 150, 60), YELLOW = new Color(225, 170, 0), RED = new Color(205, 45, 45);
    private static final Color GREY = new Color(140, 140, 140), INK = new Color(30, 30, 30), PAPER = new Color(250, 250, 247);
    private static final Color BALL = new Color(235, 200, 30), HIVE = new Color(120, 90, 40), AIM = new Color(200, 0, 160);

    /** What the window asks of the Shot Lab. Called on Swing's thread; the backend must return quickly. */
    public interface Backend {
        ShotLabView view();

        /** The controls to show in the side panel, in order. */
        List<Control> controls();

        void dragRobot(double xIn, double yIn);

        void dragAim(double xIn, double yIn);

        /** The mouse let go after a drag: time for the real physics. */
        void dragEnded();

        /** A typed number or a choice; value as text. */
        void edit(String key, String value);

        void command(String key);

        /** A click on one of the view's marks (by its index in ShotLabView.marks). */
        void clickMark(int index);

        /** Called (on any thread) whenever the view changed. */
        void onChange(Runnable r);
    }

    /** One control in the side panel. */
    public static final class Control {
        public enum Kind { FIELD, CHOICE, CHECK, BUTTON, NOTE }

        public final Kind kind;
        public final String key, label, group;
        public final String[] options;

        public Control(Kind kind, String group, String key, String label, String... options) {
            this.kind = kind;
            this.group = group;
            this.key = key;
            this.label = label;
            this.options = options;
        }
    }

    private final JFrame frame;
    private JScrollPane sideScroll;
    private final Backend backend;
    private final Views views = new Views();
    private final Map<String, JComponent> inputs = new LinkedHashMap<>();
    private volatile boolean closed;

    private ShotLabWindow(String title, Backend backend) {
        this.backend = backend;
        frame = new JFrame(title);
        frame.setDefaultCloseOperation(WindowConstants.DISPOSE_ON_CLOSE);
        frame.addWindowListener(new WindowAdapter() {
            @Override
            public void windowClosed(WindowEvent e) {
                closed = true;
            }

            @Override
            public void windowClosing(WindowEvent e) {
                closed = true;
            }
        });
        JPanel side = new JPanel();
        side.setLayout(new BoxLayout(side, BoxLayout.Y_AXIS));
        side.setBorder(BorderFactory.createEmptyBorder(4, 4, 4, 4));
        JPanel group = null;
        String groupName = null;
        GridBagConstraints c = new GridBagConstraints();
        int row = 0;
        for (Control ctl : backend.controls()) {
            if (group == null || !ctl.group.equals(groupName)) {
                group = new JPanel(new GridBagLayout());
                group.setBorder(BorderFactory.createTitledBorder(ctl.group));
                group.setAlignmentX(Component.LEFT_ALIGNMENT);
                side.add(group);
                groupName = ctl.group;
                row = 0;
            }
            c.gridy = row++;
            c.insets = new Insets(1, 2, 1, 2);
            c.anchor = GridBagConstraints.WEST;
            c.fill = GridBagConstraints.HORIZONTAL;
            c.weightx = 0;
            c.gridwidth = 1;
            switch (ctl.kind) {
                case FIELD: {
                    c.gridx = 0;
                    group.add(new JLabel(ctl.label), c);
                    JTextField f = new JTextField(8);
                    f.addActionListener(e -> backend.edit(ctl.key, f.getText()));
                    f.addFocusListener(new FocusAdapter() {
                        @Override
                        public void focusLost(FocusEvent e) {
                            backend.edit(ctl.key, f.getText());
                        }
                    });
                    c.gridx = 1;
                    c.weightx = 1;
                    group.add(f, c);
                    inputs.put(ctl.key, f);
                    break;
                }
                case CHOICE: {
                    c.gridx = 0;
                    group.add(new JLabel(ctl.label), c);
                    JComboBox<String> box = new JComboBox<>(ctl.options);
                    box.addActionListener(e -> {
                        if (box.isFocusOwner() || box.isPopupVisible()) backend.edit(ctl.key, (String) box.getSelectedItem());
                    });
                    c.gridx = 1;
                    c.weightx = 1;
                    group.add(box, c);
                    inputs.put(ctl.key, box);
                    break;
                }
                case CHECK: {
                    JCheckBox box = new JCheckBox(ctl.label);
                    box.addActionListener(e -> backend.edit(ctl.key, Boolean.toString(box.isSelected())));
                    c.gridx = 0;
                    c.gridwidth = 2;
                    group.add(box, c);
                    inputs.put(ctl.key, box);
                    break;
                }
                case BUTTON: {
                    JButton b = new JButton(ctl.label);
                    b.addActionListener(e -> backend.command(ctl.key));
                    c.gridx = 0;
                    c.gridwidth = 2;
                    group.add(b, c);
                    break;
                }
                default: {
                    JLabel note = new JLabel("<html><body style='width:215px'>" + ctl.label + "</body></html>");
                    note.setFont(note.getFont().deriveFont(Font.PLAIN, 11f));
                    c.gridx = 0;
                    c.gridwidth = 2;
                    group.add(note, c);
                    if (!ctl.key.isEmpty()) inputs.put(ctl.key, note);
                }
            }
        }
        JScrollPane scroll = new JScrollPane(side, JScrollPane.VERTICAL_SCROLLBAR_AS_NEEDED, JScrollPane.HORIZONTAL_SCROLLBAR_NEVER);
        scroll.setPreferredSize(new Dimension(345, 680));
        sideScroll = scroll;
        scroll.getVerticalScrollBar().setUnitIncrement(16);
        JPanel root = new JPanel(new BorderLayout());
        root.add(scroll, BorderLayout.WEST);
        root.add(views, BorderLayout.CENTER);
        frame.setContentPane(root);
        frame.setSize(1280, 720);
        frame.setLocationByPlatform(true);
        MouseAdapter mouse = views.mouse();
        views.addMouseListener(mouse);
        views.addMouseMotionListener(mouse);
        // Redraw at most every 30 ms however often the backend changes: the drag stays smooth.
        Timer repaint = new Timer(30, e -> refresh());
        repaint.setRepeats(false);
        backend.onChange(() -> SwingUtilities.invokeLater(() -> {
            if (!repaint.isRunning()) repaint.start();
        }));
    }

    /** Opens the window (on Swing's thread) and returns once it shows. */
    public static ShotLabWindow open(String title, Backend backend) throws Exception {
        AtomicReference<ShotLabWindow> w = new AtomicReference<>();
        SwingUtilities.invokeAndWait(() -> {
            ShotLabWindow win = new ShotLabWindow(title, backend);
            win.refresh();
            win.frame.setVisible(true);
            w.set(win);
        });
        return w.get();
    }

    public boolean isClosed() {
        return closed;
    }

    public void close() {
        SwingUtilities.invokeLater(frame::dispose);
    }

    /** Sets the window's outer size, pixels. */
    public void setSize(int w, int h) throws Exception {
        SwingUtilities.invokeAndWait(() -> frame.setSize(w, h));
    }

    /** Scrolls the side panel to its top (0) or bottom (1). */
    public void scrollSide(double fraction) throws Exception {
        SwingUtilities.invokeAndWait(() -> frame.getContentPane().validate());
        SwingUtilities.invokeAndWait(() -> {
            javax.swing.JScrollBar bar = sideScroll.getVerticalScrollBar();
            bar.setValue((int) Math.round(fraction * (bar.getMaximum() - bar.getVisibleAmount())));
        });
    }

    /** Writes what the window shows now (its contents, not the title bar) to a PNG. */
    public void saveScreenshot(String path) throws Exception {
        AtomicReference<Exception> err = new AtomicReference<>();
        SwingUtilities.invokeAndWait(() -> {
            refresh();
            Component root = frame.getContentPane();
            BufferedImage img = new BufferedImage(root.getWidth(), root.getHeight(), BufferedImage.TYPE_INT_RGB);
            Graphics2D g = img.createGraphics();
            root.paint(g);
            g.dispose();
            try {
                File f = new File(path);
                if (f.getParentFile() != null) f.getParentFile().mkdirs();
                ImageIO.write(img, "png", f);
            } catch (Exception e) {
                err.set(e);
            }
        });
        if (err.get() != null) throw err.get();
    }

    private void refresh() {
        ShotLabView v = backend.view();
        views.view = v;
        for (Map.Entry<String, JComponent> e : inputs.entrySet()) {
            String value = v.fields.get(e.getKey());
            if (value == null) continue;
            JComponent c = e.getValue();
            if (c.isFocusOwner()) continue;
            if (c instanceof JTextField) {
                if (!((JTextField) c).getText().equals(value)) ((JTextField) c).setText(value);
            } else if (c instanceof JComboBox) {
                JComboBox<?> box = (JComboBox<?>) c;
                if (!value.equals(box.getSelectedItem())) box.setSelectedItem(value);
            } else if (c instanceof JCheckBox) {
                ((JCheckBox) c).setSelected(Boolean.parseBoolean(value));
            } else if (c instanceof JLabel) {
                String html = "<html><body style='width:215px'>" + value + "</body></html>";
                if (!html.equals(((JLabel) c).getText())) {
                    ((JLabel) c).setText(html);
                    c.revalidate();   // its height changed: the side panel lays out again
                }
            }
        }
        views.repaint();
    }

    /** The drawing: header, field from above, side, front, opening, numbers. */
    private final class Views extends JPanel {
        volatile ShotLabView view = new ShotLabView();
        /** Field view placement: pixels per inch and the centre, set each paint. */
        private double fieldScale = 1, fieldCx, fieldCy;

        Views() {
            setBackground(PAPER);
            setPreferredSize(new Dimension(950, 680));
        }

        double fieldX(double px) {
            return (px - fieldCx) / fieldScale;
        }

        double fieldY(double py) {
            return -(py - fieldCy) / fieldScale;
        }

        MouseAdapter mouse() {
            return new MouseAdapter() {
                int dragging;   // 0 none, 1 robot, 2 aim

                @Override
                public void mousePressed(MouseEvent e) {
                    ShotLabView v = view;
                    double x = fieldX(e.getX()), y = fieldY(e.getY());
                    dragging = 0;
                    if (Math.abs(x) > FIELD_HALF_IN + 2 || Math.abs(y) > FIELD_HALF_IN + 2) return;
                    double toAim = Math.hypot(x - v.aimX, y - v.aimY), toRobot = Math.hypot(x - v.robotX, y - v.robotY);
                    if (toAim < 5 && toAim < toRobot) dragging = 2;
                    else if (toRobot < 11) dragging = 1;
                    else {
                        for (int i = 0; i < v.marks.size(); i++) {
                            ShotLabView.Mark m = v.marks.get(i);
                            if (Math.hypot(x - m.x, y - m.y) < 3.5) {
                                backend.clickMark(i);
                                return;
                            }
                        }
                    }
                }

                @Override
                public void mouseDragged(MouseEvent e) {
                    double x = fieldX(e.getX()), y = fieldY(e.getY());
                    if (dragging == 1) backend.dragRobot(x, y);
                    else if (dragging == 2) backend.dragAim(x, y);
                }

                @Override
                public void mouseReleased(MouseEvent e) {
                    if (dragging != 0) backend.dragEnded();
                    dragging = 0;
                }
            };
        }

        @Override
        protected void paintComponent(Graphics g0) {
            super.paintComponent(g0);
            Graphics2D g = (Graphics2D) g0;
            g.setRenderingHint(RenderingHints.KEY_ANTIALIASING, RenderingHints.VALUE_ANTIALIAS_ON);
            g.setRenderingHint(RenderingHints.KEY_TEXT_ANTIALIASING, RenderingHints.VALUE_TEXT_ANTIALIAS_ON);
            ShotLabView v = view;
            int w = getWidth(), h = getHeight();
            int header = 64, status = 20, gap = 8;
            header(g, v, w, header);
            int fieldSide = Math.max(200, Math.min(h - header - status - gap - 30, (int) (w * 0.52)));
            field(g, v, 4, header, fieldSide);
            Graphics2D t = (Graphics2D) g.create();
            t.setColor(INK);
            t.setFont(new Font(Font.SANS_SERIF, Font.PLAIN, 11));
            int ty = header + fieldSide + 12;
            for (String part : wrap(v.heatTitle, t.getFontMetrics(), fieldSide - 4)) {
                if (ty > h - status) break;
                t.drawString(part.trim(), 6, ty);
                ty += t.getFontMetrics().getHeight();
            }
            t.dispose();
            int rx = fieldSide + 4 + gap, rw = w - rx - 4, avail = h - header - status;
            int sideH = (int) (avail * 0.30), frontH = (int) (avail * 0.30);
            elevation(g, v, rx, header, rw, sideH, true);
            elevation(g, v, rx, header + sideH + 2, rw, frontH, false);
            int low = header + sideH + frontH + 4, lowH = avail - sideH - frontH - 4;
            int openW = Math.min(lowH * 10 / 7 + 10, rw / 2);
            opening(g, v, rx, low, openW, lowH);
            lines(g, v, rx + openW + 6, low, rw - openW - 6, lowH);
            g.setColor(INK);
            g.setFont(new Font(Font.SANS_SERIF, Font.PLAIN, 12));
            g.drawString(v.status, 6, h - 6);
        }

        private void header(Graphics2D g, ShotLabView v, int w, int hh) {
            g.setColor(v.verdictSign > 0 ? new Color(225, 245, 225) : v.verdictSign < 0 ? new Color(250, 225, 225) : new Color(236, 236, 236));
            g.fillRect(0, 0, w, hh - 4);
            g.setColor(v.verdictSign > 0 ? GREEN.darker() : v.verdictSign < 0 ? RED.darker() : INK);
            g.setFont(new Font(Font.SANS_SERIF, Font.BOLD, 26));
            g.drawString(v.verdict, 10, 32);
            g.setColor(INK);
            g.setFont(new Font(Font.SANS_SERIF, Font.BOLD, 17));
            g.drawString(v.room, 10, 54);
        }

        private Color level(int l, int alpha) {
            Color c = l == 2 ? GREEN : l == 1 ? YELLOW : l == 0 ? RED : GREY;
            return new Color(c.getRed(), c.getGreen(), c.getBlue(), alpha);
        }

        private void field(Graphics2D g, ShotLabView v, int x0, int y0, int side) {
            fieldScale = (side - 8) / (2 * FIELD_HALF_IN);
            fieldCx = x0 + side / 2.0;
            fieldCy = y0 + side / 2.0;
            Graphics2D f = (Graphics2D) g.create();
            f.setColor(new Color(225, 225, 225));
            f.fill(rect(-FIELD_HALF_IN, -FIELD_HALF_IN, FIELD_HALF_IN, FIELD_HALF_IN));
            f.setColor(new Color(205, 205, 205));
            f.setStroke(new BasicStroke(1f));
            for (int i = -3; i <= 3; i++) {   // the 24 in tiles
                double t = i * FIELD_HALF_IN / 3;
                f.draw(line(t, -FIELD_HALF_IN, t, FIELD_HALF_IN));
                f.draw(line(-FIELD_HALF_IN, t, FIELD_HALF_IN, t));
            }
            for (int i = 0; i < v.heatLevel.length; i++) {
                if (v.heatLevel[i] < 0) continue;
                double s = v.heatStepIn / 2;
                f.setColor(level(v.heatLevel[i], 110));
                f.fill(rect(v.heatX[i] - s, v.heatY[i] - s, v.heatX[i] + s, v.heatY[i] + s));
            }
            f.setColor(INK);
            f.setStroke(new BasicStroke(2f));
            f.draw(rect(-FIELD_HALF_IN, -FIELD_HALF_IN, FIELD_HALF_IN, FIELD_HALF_IN));
            f.setFont(new Font(Font.SANS_SERIF, Font.PLAIN, 11));
            f.drawString("audience this side", (float) (fieldCx - 45), (float) (fieldCy + FIELD_HALF_IN * fieldScale - 3));
            for (double[] box : v.cellBoxes) {
                f.setColor(new Color(HIVE.getRed(), HIVE.getGreen(), HIVE.getBlue(), 60));
                f.fill(plan(box));
                f.setColor(HIVE);
                f.setStroke(new BasicStroke(1f));
                f.draw(plan(box));
            }
            if (v.opening.length == 12) {
                f.setColor(AIM);
                f.setStroke(new BasicStroke(3f));
                f.draw(line(v.opening[0], v.opening[1], v.opening[3], v.opening[4]));
            }
            robot(f, v);   // under the marks, so a spot it stands on stays readable
            List<Rectangle2D> placed = new ArrayList<>();
            Rectangle2D inside = new Rectangle2D.Double(px(-FIELD_HALF_IN), py(FIELD_HALF_IN) + 2, 2 * FIELD_HALF_IN * fieldScale, 2 * FIELD_HALF_IN * fieldScale - 16);
            List<ShotLabView.Mark> byY = new ArrayList<>(v.marks);
            byY.sort((a, b) -> Double.compare(b.y, a.y));   // top of the screen first
            f.setFont(new Font(Font.SANS_SERIF, Font.PLAIN, 10));
            FontMetrics lm = f.getFontMetrics();
            for (ShotLabView.Mark m : byY) {
                if (!Double.isNaN(m.aimX)) {
                    f.setColor(new Color(80, 80, 80, 120));
                    f.setStroke(new BasicStroke(1f));
                    f.draw(line(m.x, m.y, m.aimX, m.aimY));
                }
                f.setColor(m.level == 3 ? new Color(60, 90, 200) : level(m.level, 255));
                double r = m.square ? 2.0 : 1.4;
                Shape s = m.square ? rect(m.x - r, m.y - r, m.x + r, m.y + r)
                        : new Ellipse2D.Double(px(m.x - r), py(m.y + r), 2 * r * fieldScale, 2 * r * fieldScale);
                f.fill(s);
                f.setColor(INK);
                f.setStroke(new BasicStroke(1f));
                f.draw(s);
                // The label beside it, pushed down until it overlaps no other label; a leader line if it moved.
                double lx = px(m.x + r) + 4, ly = py(m.y) + 4;
                Rectangle2D box = new Rectangle2D.Double(lx, ly - lm.getAscent(), lm.stringWidth(m.label) + 2, lm.getHeight());
                boolean moved = false;
                double labelY = box.getY();
                for (int k = 1; k < 80 && (overlaps(box, placed) || !inside.contains(box)); k++) {   // down a line, up one, down two...
                    int step = (k + 1) / 2 * (k % 2 == 1 ? 1 : -1);
                    box.setRect(box.getX(), labelY + step * lm.getHeight(), box.getWidth(), box.getHeight());
                    moved = true;
                }
                placed.add(box);
                if (moved) {
                    f.setColor(new Color(80, 80, 80));
                    f.draw(new Line2D.Double(px(m.x), py(m.y), box.getX(), box.getY() + box.getHeight() / 2));
                }
                f.setColor(INK);
                f.drawString(m.label, (float) box.getX(), (float) (box.getY() + lm.getAscent()));
            }
            // today's aim, the robot, the turret line, the arc in plan
            f.setColor(GREY);
            f.setStroke(new BasicStroke(1.5f));
            f.draw(new Ellipse2D.Double(px(v.todayAimX) - 5, py(v.todayAimY) - 5, 10, 10));
            f.setColor(new Color(0, 0, 0, 90));
            f.setStroke(new BasicStroke(1f, BasicStroke.CAP_BUTT, BasicStroke.JOIN_MITER, 10, new float[] {4, 4}, 0));
            f.draw(line(v.pivotX, v.pivotY, v.aimX, v.aimY));
            arcPlan(f, v);
            f.setColor(AIM);
            f.setStroke(new BasicStroke(2f));
            f.draw(new Ellipse2D.Double(px(v.aimX) - 6, py(v.aimY) - 6, 12, 12));
            f.draw(line(v.aimX - 4, v.aimY, v.aimX + 4, v.aimY));
            f.draw(line(v.aimX, v.aimY - 4, v.aimX, v.aimY + 4));
            f.dispose();
        }

        private void robot(Graphics2D f, ShotLabView v) {
            double c = Math.cos(v.robotHeadingRad), s = Math.sin(v.robotHeadingRad);
            double[][] corners = {{ROBOT_LONG_IN / 2, ROBOT_WIDE_IN / 2}, {-ROBOT_LONG_IN / 2, ROBOT_WIDE_IN / 2},
                    {-ROBOT_LONG_IN / 2, -ROBOT_WIDE_IN / 2}, {ROBOT_LONG_IN / 2, -ROBOT_WIDE_IN / 2}};
            Path2D p = new Path2D.Double();
            for (int i = 0; i < 4; i++) {
                double x = v.robotX + corners[i][0] * c - corners[i][1] * s, y = v.robotY + corners[i][0] * s + corners[i][1] * c;
                if (i == 0) p.moveTo(px(x), py(y));
                else p.lineTo(px(x), py(y));
            }
            p.closePath();
            f.setColor(v.red ? new Color(230, 90, 90, 200) : new Color(80, 120, 230, 200));
            f.fill(p);
            f.setColor(INK);
            f.setStroke(new BasicStroke(1.5f));
            f.draw(p);
            f.draw(line(v.robotX, v.robotY, v.robotX + c * ROBOT_LONG_IN / 2, v.robotY + s * ROBOT_LONG_IN / 2));
            f.fill(new Ellipse2D.Double(px(v.pivotX) - 3, py(v.pivotY) - 3, 6, 6));
        }

        private void arcPlan(Graphics2D f, ShotLabView v) {
            if (v.arc.length < 6) return;
            f.setColor(v.arcIsPhysics ? new Color(200, 150, 0) : new Color(200, 150, 0, 130));
            f.setStroke(new BasicStroke(2f));
            Path2D p = new Path2D.Double();
            p.moveTo(px(v.arc[0]), py(v.arc[1]));
            for (int i = 3; i < v.arc.length; i += 3) p.lineTo(px(v.arc[i]), py(v.arc[i + 1]));
            f.draw(p);
        }

        /** The side view (looking along X, from the audience's right: +Y to the right) or the front view (from the
         *  audience, +X to the right). Both hives' cells, the ball's path, height marks. */
        private void elevation(Graphics2D g, ShotLabView v, int x0, int y0, int w, int h, boolean side) {
            g.setColor(Color.WHITE);
            g.fillRect(x0, y0, w, h);
            g.setColor(new Color(190, 190, 190));
            g.drawRect(x0, y0, w, h);
            double zTop = 78, pad = 14;
            double s = Math.min((w - 2 * pad) / (2 * FIELD_HALF_IN), (h - 2 * pad) / zTop);
            double cx = x0 + w / 2.0, floor = y0 + h - pad;
            Graphics2D f = (Graphics2D) g.create();
            f.clipRect(x0, y0, w, h);
            f.setColor(new Color(235, 235, 235));
            for (int z = 12; z < zTop; z += 12) f.draw(new Line2D.Double(cx - FIELD_HALF_IN * s, floor - z * s, cx + FIELD_HALF_IN * s, floor - z * s));
            f.setColor(INK);
            f.setStroke(new BasicStroke(2f));
            f.draw(new Line2D.Double(cx - FIELD_HALF_IN * s, floor, cx + FIELD_HALF_IN * s, floor));
            f.setStroke(new BasicStroke(1f));
            for (double[] box : v.cellBoxes) {
                f.setColor(HIVE);
                int[][] edges = {{0, 1}, {1, 2}, {2, 3}, {3, 0}, {4, 5}, {5, 6}, {6, 7}, {7, 4}, {0, 4}, {1, 5}, {2, 6}, {3, 7}};
                for (int[] e : edges) {
                    double a = side ? box[3 * e[0] + 1] : box[3 * e[0]], b = side ? box[3 * e[1] + 1] : box[3 * e[1]];
                    f.draw(new Line2D.Double(cx + a * s, floor - box[3 * e[0] + 2] * s, cx + b * s, floor - box[3 * e[1] + 2] * s));
                }
            }
            if (v.opening.length == 12) {
                f.setColor(AIM);
                f.setStroke(new BasicStroke(3f));
                Path2D p = new Path2D.Double();
                for (int i = 0; i < 4; i++) {
                    double a = side ? v.opening[3 * i + 1] : v.opening[3 * i];
                    if (i == 0) p.moveTo(cx + a * s, floor - v.opening[3 * i + 2] * s);
                    else p.lineTo(cx + a * s, floor - v.opening[3 * i + 2] * s);
                }
                p.closePath();
                f.draw(p);
            }
            if (v.arc.length >= 6) {
                f.setColor(v.arcIsPhysics ? new Color(200, 150, 0) : new Color(200, 150, 0, 130));
                f.setStroke(new BasicStroke(2f));
                Path2D p = new Path2D.Double();
                for (int i = 0; i < v.arc.length; i += 3) {
                    double a = side ? v.arc[i + 1] : v.arc[i];
                    if (i == 0) p.moveTo(cx + a * s, floor - v.arc[i + 2] * s);
                    else p.lineTo(cx + a * s, floor - v.arc[i + 2] * s);
                }
                f.draw(p);
                f.setColor(BALL);
                for (int i = 0; i < v.arc.length; i += 3 * 5) {
                    double a = side ? v.arc[i + 1] : v.arc[i], r = v.ballRadiusIn * s;
                    f.fill(new Ellipse2D.Double(cx + a * s - r, floor - v.arc[i + 2] * s - r, 2 * r, 2 * r));
                }
            }
            f.setColor(INK);
            f.setFont(new Font(Font.SANS_SERIF, Font.BOLD, 12));
            f.drawString(side ? "From the side (audience on the left)" : "From the audience", x0 + 6, y0 + 14);
            f.setFont(new Font(Font.SANS_SERIF, Font.PLAIN, 10));
            f.drawString("lines every 12 in", x0 + w - 90, y0 + 14);
            f.dispose();
        }

        /** The opening straight on, as the robot sees it, with the ball's outline where its centre crosses. */
        private void opening(Graphics2D g, ShotLabView v, int x0, int y0, int w, int h) {
            g.setColor(Color.WHITE);
            g.fillRect(x0, y0, w, h);
            g.setColor(new Color(190, 190, 190));
            g.drawRect(x0, y0, w, h);
            double hw = v.openingHalfWidthIn, hh = v.openingHalfHeightIn, pad = 22;
            double s = Math.min((w - 2 * pad) / (2 * hw + 8), (h - 2 * pad - 14) / (2 * hh + 8));
            double cx = x0 + w / 2.0, cy = y0 + 14 + (h - 14) / 2.0;
            Graphics2D f = (Graphics2D) g.create();
            f.clipRect(x0, y0, w, h);
            f.setColor(new Color(60, 45, 20));
            f.fill(new Rectangle2D.Double(cx - hw * s, cy - hh * s, 2 * hw * s, 2 * hh * s));
            f.setColor(HIVE);
            f.setStroke(new BasicStroke(3f));
            f.draw(new Rectangle2D.Double(cx - hw * s, cy - hh * s, 2 * hw * s, 2 * hh * s));
            if (!Double.isNaN(v.crossAcrossIn)) {
                double r = v.ballRadiusIn * s;
                double bx = cx + v.crossAcrossIn * s, by = cy - v.crossUpIn * s;
                f.setColor(v.verdictSign > 0 ? BALL : new Color(235, 120, 100));
                f.fill(new Ellipse2D.Double(bx - r, by - r, 2 * r, 2 * r));
                f.setColor(INK);
                f.setStroke(new BasicStroke(1.5f));
                f.draw(new Ellipse2D.Double(bx - r, by - r, 2 * r, 2 * r));
            }
            f.setColor(INK);
            f.setFont(new Font(Font.SANS_SERIF, Font.BOLD, 12));
            f.drawString("The opening, as the robot sees it", x0 + 6, y0 + 14);
            f.setFont(new Font(Font.SANS_SERIF, Font.PLAIN, 10));
            f.drawString(String.format(Locale.ROOT, "%.0f x %.0f in", 2 * hw, 2 * hh), (float) (cx - 22), (float) (cy + hh * s + 14));
            f.dispose();
        }

        private void lines(Graphics2D g, ShotLabView v, int x0, int y0, int w, int h) {
            Graphics2D f = (Graphics2D) g.create();
            f.clipRect(x0, y0, w, h);
            f.setColor(INK);
            f.setFont(new Font(Font.SANS_SERIF, Font.PLAIN, 12));
            FontMetrics fm = f.getFontMetrics();
            int y = y0 + 14;
            for (String line : v.lines) {
                for (String part : wrap(line, fm, w - 4)) {
                    if (y > y0 + h) break;
                    f.drawString(part, x0 + 2, y);
                    y += fm.getHeight();
                }
            }
            f.dispose();
        }

        private List<String> wrap(String s, FontMetrics fm, int w) {
            List<String> out = new ArrayList<>();
            StringBuilder cur = new StringBuilder();
            for (String word : s.split(" ")) {
                String next = cur.length() == 0 ? word : cur + " " + word;
                if (fm.stringWidth(next) > w && cur.length() > 0) {
                    out.add(cur.toString());
                    cur = new StringBuilder("   " + word);
                } else {
                    cur = new StringBuilder(next);
                }
            }
            out.add(cur.toString());
            return out;
        }

        private boolean overlaps(Rectangle2D box, List<Rectangle2D> placed) {
            for (Rectangle2D p : placed) if (p.intersects(box)) return true;
            return false;
        }

        private double px(double x) {
            return fieldCx + x * fieldScale;
        }

        private double py(double y) {
            return fieldCy - y * fieldScale;
        }

        private Shape rect(double x1, double y1, double x2, double y2) {
            return new Rectangle2D.Double(px(Math.min(x1, x2)), py(Math.max(y1, y2)), Math.abs(x2 - x1) * fieldScale, Math.abs(y2 - y1) * fieldScale);
        }

        private Shape line(double x1, double y1, double x2, double y2) {
            return new Line2D.Double(px(x1), py(y1), px(x2), py(y2));
        }

        /** A cell box's outline from above: the hull of its 8 corners' x, y. */
        private Shape plan(double[] box) {
            double minX = Double.MAX_VALUE, maxX = -Double.MAX_VALUE, minY = Double.MAX_VALUE, maxY = -Double.MAX_VALUE;
            for (int i = 0; i < 8; i++) {
                minX = Math.min(minX, box[3 * i]);
                maxX = Math.max(maxX, box[3 * i]);
                minY = Math.min(minY, box[3 * i + 1]);
                maxY = Math.max(maxY, box[3 * i + 1]);
            }
            return rect(minX, minY, maxX, maxY);
        }
    }
}
