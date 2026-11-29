package raidzero.robot.subsystems.drive;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.List;
import org.junit.jupiter.api.Test;
import raidzero.lib.LimelightState;

class LimelightTest {
    @Test
    void averagesHeadingsAcrossThe180DegreeWrap() {
        double average = Limelight.averageHeadings(List.of(179.5, -179.5));

        assertTrue(Math.abs(Math.abs(average) - 180.0) < 0.001);
    }

    @Test
    void averagesAHeadingListWithAZeroControl() {
        double average = Limelight.averageHeadings(List.of(-1.0, 1.0));

        assertEquals(0.0, average, 0.001);
    }

    @Test
    void returnsNoValueWhenThereAreNoHeadings() {
        assertTrue(Double.isNaN(Limelight.averageHeadings(List.of())));
    }

    @Test
    void rejectsDuplicateOrOlderTimestamps() {
        assertTrue(LimelightState.isDuplicateTimestamp(1.25, 1.25));
        assertTrue(LimelightState.isDuplicateTimestamp(1.24, 1.25));
    }

    @Test
    void acceptsANewerTimestamp() {
        assertTrue(!LimelightState.isDuplicateTimestamp(1.26, 1.25));
    }
}
