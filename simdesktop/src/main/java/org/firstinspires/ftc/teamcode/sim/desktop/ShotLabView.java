package org.firstinspires.ftc.teamcode.sim.desktop;

import java.util.ArrayList;
import java.util.List;

/**
 * Everything the Shot Lab window draws, at one moment, as plain numbers (docs/SHOT_LAB.md). The Shot Lab's
 * controller (TeamCode's test source set) fills it; the window only reads it. Field frame, inches: +X toward the
 * audience's right, +Y away from the audience, z up from the floor.
 */
public final class ShotLabView {

    /** Which alliance and cell. */
    public boolean red = true, north;
    /** Robot centre and heading (radians CCW from +X), turret pivot, where the turret points, today's robot's aim point. */
    public double robotX, robotY, robotHeadingRad, pivotX, pivotY, aimX, aimY, todayAimX, todayAimY;
    public boolean manual, movingHood;
    public double hoodDeg, rpm, grip, dragPerInch;
    /** The ball's path, x0, y0, z0, x1, ...; true once it is the physics' path, not the quick one. */
    public double[] arc = new double[0];
    public boolean arcIsPhysics;
    /** Where the centre crosses the opening, as seen from the robot: across (right +) and up from the middle, inches. */
    public double crossAcrossIn = Double.NaN, crossUpIn = Double.NaN;
    /** The opening's half width and half height, and the ball's radius, inches. */
    public double openingHalfWidthIn = 10, openingHalfHeightIn = 7, ballRadiusIn = 1.4;
    /** Cell outlines, each 8 corners x, y, z (a box: 0-3 the bottom face, 4-7 the top, same order), both hives. */
    public List<double[]> cellBoxes = new ArrayList<>();
    /** The up cell's opening as 4 corners x, y, z, for highlighting. */
    public double[] opening = new double[0];
    /** Big lines: the verdict ("IN, 1.7 in to spare") and the room for error ("speed -60 / +80 rpm, aim +-2.0 deg"). */
    public String verdict = "", room = "";
    /** 0 unknown, 1 in, -1 out. */
    public int verdictSign;
    /** Smaller lines under them: the shot's numbers, today's robot, warnings. */
    public List<String> lines = new ArrayList<>();
    /** One line at the bottom: what is running, how long the last answer took. */
    public String status = "";
    /** The heat map: centres x, y and a level each (-1 not yet, 0 miss, 1 little room, 2 plenty), squares stepIn wide. */
    public double[] heatX = new double[0], heatY = new double[0];
    public int[] heatLevel = new int[0];
    public double heatStepIn = 4;
    public String heatTitle = "";
    /** Marks on the field: x, y, a colour level as for the heat map (or 3 neutral), and a label. */
    public List<Mark> marks = new ArrayList<>();
    /** The text fields' values, by name, as the controller holds them. */
    public java.util.Map<String, String> fields = new java.util.LinkedHashMap<>();

    /** A labelled point on the field (a real volley, a saved spot). Lines join it to its aim point if that is set. */
    public static final class Mark {
        public final double x, y, aimX, aimY;
        public final int level;
        public final String label;
        public final boolean square;

        public Mark(double x, double y, double aimX, double aimY, int level, String label, boolean square) {
            this.x = x;
            this.y = y;
            this.aimX = aimX;
            this.aimY = aimY;
            this.level = level;
            this.label = label;
            this.square = square;
        }
    }
}
