package org.firstinspires.ftc.teamcode.auto;

import static org.junit.Assert.assertEquals;

import org.firstinspires.ftc.teamcode.field.Cell;
import org.junit.Test;

public class TipPredictorTest {
  @Test
  public void callsTheTipOnTheThirdBallThenTheEighth() {
    TipPredictor tips = new TipPredictor(Cell.AUDIENCE);
    tips.onBall(1.0);
    tips.onBall(1.4);
    assertEquals(Cell.AUDIENCE, tips.cell());
    tips.onBall(1.8);
    assertEquals("the fourth ball goes to the Cell now up", Cell.SCORING, tips.cell());
    tips.onVision(Cell.SCORING, 0, 2.6); // The tags then agree: not a second tip
    assertEquals(Cell.SCORING, tips.cell());
    for (int i = 0; i < 7; i++) {
      tips.onBall(3 + i);
    }
    assertEquals(Cell.SCORING, tips.cell());
    tips.onBall(10);
    assertEquals(Cell.AUDIENCE, tips.cell());
  }

  @Test
  public void aTipTheTagsSeeFirstIsTaken() {
    TipPredictor tips = new TipPredictor(Cell.AUDIENCE);
    tips.onBall(1.0);
    tips.onVision(Cell.SCORING, 0, 1.5); // Partner balls tipped it
    assertEquals(Cell.SCORING, tips.cell());
    assertEquals(0, tips.ballsSinceTip());
  }

  @Test
  public void aCalledTipTheTagsKeepDenyingIsUndone() {
    TipPredictor tips = new TipPredictor(Cell.AUDIENCE);
    tips.onBall(1.0);
    tips.onBall(1.4);
    tips.onBall(1.8); // Called: SCORING
    tips.onVision(Cell.AUDIENCE, 10, 2.0);
    tips.onVision(Cell.AUDIENCE, 20, 2.5); // Ball still in the air: no say yet
    assertEquals(Cell.SCORING, tips.cell());
    tips.onVision(Cell.AUDIENCE, 20, 1.8 + TipPredictor.LAND_S + 0.01);
    tips.onVision(Cell.AUDIENCE, 22, 3.5);
    assertEquals(Cell.SCORING, tips.cell());
    tips.onVision(Cell.AUDIENCE, 20 + TipPredictor.UNDO_FRAMES, 3.6);
    assertEquals(Cell.AUDIENCE, tips.cell());
  }

  @Test
  public void aSinkingCellIsATipWhateverTheCount() {
    // 30 Nov 12:35: one ball counted of the preloads, and the near Cell's tags sinking from 4.4 s
    TipPredictor tips = new TipPredictor(Cell.AUDIENCE);
    tips.onBall(3.4);
    tips.onSinking(5.0);
    assertEquals(Cell.SCORING, tips.cell());
    tips.onSinking(5.2); // Seen again: still the one tip
    assertEquals(Cell.SCORING, tips.cell());
    tips.onVision(Cell.AUDIENCE, 40, 9.0); // No frames at the check: the call stands
    tips.onVision(Cell.AUDIENCE, 40, 10.0);
    assertEquals(Cell.SCORING, tips.cell());
    tips.onVision(Cell.SCORING, 0, 21.0); // The tags then show it: not a second tip
    assertEquals(Cell.SCORING, tips.cell());
  }

  @Test
  public void aSinkTheTagsThenDenyIsUndone() {
    TipPredictor tips = new TipPredictor(Cell.AUDIENCE);
    tips.onSinking(5.0);
    tips.onVision(Cell.AUDIENCE, 10, 7.0); // After LAND_S, frames still showing it up
    tips.onVision(Cell.AUDIENCE, 13, 7.5);
    assertEquals(Cell.AUDIENCE, tips.cell());
  }
}
