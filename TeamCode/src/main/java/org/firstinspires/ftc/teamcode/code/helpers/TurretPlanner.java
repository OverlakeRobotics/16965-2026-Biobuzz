package org.firstinspires.ftc.teamcode.code.helpers;

import org.firstinspires.ftc.teamcode.code.parts.Turret;

import java.util.Arrays;

// NOT USED FOR NOW: both turrets always face the same direction (RobotHardware.aimTurrets), which keeps
// them clear of each other without this. Kept for when they aim separately again.
//
// Picks where each turret turns next so the two never hit each other. They sit close enough that at some
// pairs of angles they collide, so neither can just turn straight to its own target.
//
// The clearance grid (assets/turretClearance.bin) says, for every pair of whole-degree turret angles
// (pollen, nectar), whether the turrets are clear of each other there. It's the grid from the CAD team's
// turret rotation planner: December 2 CAD with the hoods on, 5 mm of margin, 1 degree of tracking error
// allowed for. TODO: regenerate it when the CAD changes.
//
// Angles are Turret's: degrees from the robot's left, counter-clockwise positive. Each turret's run a full
// turn around its own center (see Turret), so the grid here has one row or column per degree of each
// turret's travel, starting half a turn below its center.
//
// When both turrets can't point at their targets together, pollen gets its target and nectar stops as close
// to its own as is clear (nectarYielding).
public class TurretPlanner {
    private static final int SIZE = 361;   // half a turn each way from a turret's center, one cell per degree
    private static final int CELLS = SIZE * SIZE;

    // The angle of each turret's first row / column of cells (its center - 180)
    private final int pollenStart, nectarStart;
    // A cell is the pair (pollen, nectar), at index (pollen - pollenStart) * SIZE + (nectar - nectarStart)
    private final boolean[] clear = new boolean[CELLS];
    // blockedBefore[p * (SIZE + 1) + n]: how many cells with pollen index < p and nectar index < n aren't
    // clear. Makes "is this whole box of cells clear" four lookups.
    private final int[] blockedBefore = new int[(SIZE + 1) * (SIZE + 1)];
    // How many one-degree moves each cell is from the cell last given to flood(), -1 if it can't get there
    private final int[] movesToGoal = new int[CELLS];
    private final int[] queue = new int[CELLS];
    private int floodedGoal = -1;

    // Set by plan(): where each turret turns to this loop
    public double pollenStep, nectarStep;
    // The steps are where the turrets stop, not a spot to pass through on the way
    public boolean finalStep;
    // Nectar can't point at its target without hitting pollen, so it's stopping short of it
    public boolean nectarYielding;

    // grid: the bytes of turretClearance.bin, one bit per pair of directions, each from -180 to 180 in the
    // CAD planner's frame (clockwise positive from the robot's left, so both angles are negated), at bit
    // (pollen + 180) * SIZE + (nectar + 180). Cells past a turret's minAngle / maxAngle count as blocked.
    public TurretPlanner(byte[] grid, Turret pollenTurret, Turret nectarTurret) {
        pollenStart = (int) Math.round(pollenTurret.centerAngle) - 180;
        nectarStart = (int) Math.round(nectarTurret.centerAngle) - 180;
        for (int i = 0; i < CELLS; i++) {
            int pollen = pollenStart + i / SIZE;
            int nectar = nectarStart + i % SIZE;
            int bit = (gridAngle(pollen) + 180) * SIZE + gridAngle(nectar) + 180;
            clear[i] = (grid[bit >> 3] & (1 << (bit & 7))) != 0
                    && pollen >= pollenTurret.minAngle && pollen <= pollenTurret.maxAngle
                    && nectar >= nectarTurret.minAngle && nectar <= nectarTurret.maxAngle;
        }
        for (int p = 0; p < SIZE; p++) {
            for (int n = 0; n < SIZE; n++) {
                blockedBefore[(p + 1) * (SIZE + 1) + n + 1] = (clear[p * SIZE + n] ? 0 : 1)
                        + blockedBefore[p * (SIZE + 1) + n + 1] + blockedBefore[(p + 1) * (SIZE + 1) + n]
                        - blockedBefore[p * (SIZE + 1) + n];
            }
        }
    }

    // A turret angle (whole degrees) as the CAD planner's angle for the same direction, -180 to 180
    private static int gridAngle(int angle) {
        return (int) Math.round(-AutoAimer.normalize(angle));
    }

    // Works out pollenStep / nectarStep from where the turrets are and where each should end up (angles
    // each turret can reach). Call every loop.
    public void plan(double pollenAngle, double nectarAngle, double pollenGoal, double nectarGoal) {
        int pollenAt = index(pollenAngle, pollenStart);
        int nectarAt = index(nectarAngle, nectarStart);
        int goalPollen = index(pollenGoal, pollenStart);
        int goalNectar = clearNectarNear(goalPollen, index(nectarGoal, nectarStart));
        nectarYielding = goalNectar != index(nectarGoal, nectarStart);

        if (goalNectar < 0) {
            // Pollen can't point there wherever nectar is: stay put
            setStep(pollenAt * SIZE + nectarAt, pollenAngle, nectarAngle, true);
            nectarYielding = false;
            return;
        }
        int start = pollenAt * SIZE + nectarAt;
        if (!clear[start]) {
            // Pushed or overshot to somewhere the grid doesn't call clear: get back to the nearest cell that is
            setStep(nearestClear(pollenAt, nectarAt), 0, 0, false);
            return;
        }

        int goal = goalPollen * SIZE + goalNectar;
        // If every pair of angles between here and the goal is clear, the turrets can't hit however fast
        // each one turns, so both go straight there. Otherwise follow the shortest clear route, as far
        // along it as that's still true.
        int reach = goal;
        if (!boxClear(start, goal)) {
            if (floodedGoal != goal) flood(goal);
            reach = start;
            while (true) {
                int next = towardGoal(reach);
                if (next == reach || !boxClear(start, next)) break;
                reach = next;
            }
        }
        setStep(reach, pollenGoal, nectarYielding ? nectarStart + goalNectar : nectarGoal, reach == goal);
    }

    // The steps are the cell's whole-degree angles, except on the final step, which uses the exact goals
    private void setStep(int cell, double pollenGoal, double nectarGoal, boolean isFinal) {
        finalStep = isFinal;
        pollenStep = isFinal ? pollenGoal : pollenStart + cell / SIZE;
        nectarStep = isFinal ? nectarGoal : nectarStart + cell % SIZE;
    }

    private static int index(double angle, int start) {
        return (int) Math.max(0, Math.min(SIZE - 1, Math.round(angle) - start));
    }

    // The nectar index closest to 'nectar' that's clear with pollen at 'pollen', or -1 if none is
    private int clearNectarNear(int pollen, int nectar) {
        for (int away = 0; away < SIZE; away++) {
            if (nectar - away >= 0 && clear[pollen * SIZE + nectar - away]) return nectar - away;
            if (nectar + away < SIZE && clear[pollen * SIZE + nectar + away]) return nectar + away;
        }
        return -1;
    }

    private int nearestClear(int pollen, int nectar) {
        for (int away = 1; away < SIZE; away++) {
            for (int p = Math.max(0, pollen - away); p <= Math.min(SIZE - 1, pollen + away); p++) {
                for (int n = Math.max(0, nectar - away); n <= Math.min(SIZE - 1, nectar + away); n++) {
                    if (clear[p * SIZE + n]) return p * SIZE + n;
                }
            }
        }
        return pollen * SIZE + nectar;
    }

    // True if every cell in the box with a and b at opposite corners is clear
    private boolean boxClear(int a, int b) {
        int minP = Math.min(a / SIZE, b / SIZE), maxP = Math.max(a / SIZE, b / SIZE) + 1;
        int minN = Math.min(a % SIZE, b % SIZE), maxN = Math.max(a % SIZE, b % SIZE) + 1;
        return blockedBefore[maxP * (SIZE + 1) + maxN] - blockedBefore[minP * (SIZE + 1) + maxN]
                - blockedBefore[maxP * (SIZE + 1) + minN] + blockedBefore[minP * (SIZE + 1) + minN] == 0;
    }

    // Fills movesToGoal: breadth-first out from the goal through clear cells, one turret moving one degree
    // per move. Kept until the goal cell changes.
    private void flood(int goal) {
        Arrays.fill(movesToGoal, -1);
        movesToGoal[goal] = 0;
        queue[0] = goal;
        int head = 0, tail = 1;
        while (head < tail) {
            int cell = queue[head++];
            int n = cell % SIZE;
            if (cell >= SIZE) tail = visit(cell - SIZE, cell, tail);
            if (cell < CELLS - SIZE) tail = visit(cell + SIZE, cell, tail);
            if (n > 0) tail = visit(cell - 1, cell, tail);
            if (n < SIZE - 1) tail = visit(cell + 1, cell, tail);
        }
        floodedGoal = goal;
    }

    private int visit(int cell, int from, int tail) {
        if (!clear[cell] || movesToGoal[cell] >= 0) return tail;
        movesToGoal[cell] = movesToGoal[from] + 1;
        queue[tail] = cell;
        return tail + 1;
    }

    // The neighbor of 'cell' one move closer to the flooded goal, or 'cell' itself if there's none
    private int towardGoal(int cell) {
        int closer = movesToGoal[cell] - 1;
        int n = cell % SIZE;
        if (closer < 0) return cell;
        if (cell >= SIZE && movesToGoal[cell - SIZE] == closer) return cell - SIZE;
        if (cell < CELLS - SIZE && movesToGoal[cell + SIZE] == closer) return cell + SIZE;
        if (n > 0 && movesToGoal[cell - 1] == closer) return cell - 1;
        if (n < SIZE - 1 && movesToGoal[cell + 1] == closer) return cell + 1;
        return cell;
    }
}
