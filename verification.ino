/* Integrated M2 camera verification, without a second setup() or loop(). */

/** Print one stationary tag measurement in CSV format.
 * @param tagID Learned tag ID to measure. Optional ruler/protractor references in config.h.
 */
void verifyTag(int tagID) {
  TagPose tag = rangeAndHeadingToTag(tagID);
  Serial.println(F("time_ms,id,status,height_px,x_px,lens_cm,front_cm,heading_deg,distance_error_cm,heading_error_deg"));
  Serial.print(millis()); Serial.print(','); Serial.print(tagID); Serial.print(',');
  Serial.print(tag.status);
  if (tag.status != 1) { Serial.println(F(",NA,NA,NA,NA,NA,NA,NA")); return; }
  Serial.print(','); Serial.print(tag.height); Serial.print(','); Serial.print(tag.xCenter);
  Serial.print(','); Serial.print(tag.range, 2); Serial.print(','); Serial.print(distanceFromFront(tag), 2);
  Serial.print(','); Serial.print(tag.heading, 2); Serial.print(',');
  if (ACTUAL_DISTANCE_CM >= 0) Serial.print(fabsf(tag.range - ACTUAL_DISTANCE_CM), 2);
  else Serial.print(F("NA"));
  Serial.print(',');
  if (ACTUAL_ANGLE_DEG != 999.0f) Serial.println(fabsf(tag.heading - ACTUAL_ANGLE_DEG), 2);
  else Serial.println(F("NA"));
}
