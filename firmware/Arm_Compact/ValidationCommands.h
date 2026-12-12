#pragma once
bool mountValidationFs() {
  if (!compactFsReady) {
    Serial.println("ERROR FS_MOUNT no format attempted");
    return false;
  }
  return true;
}
void validationInfo() {
  Serial.printf(
      "CALIBRATION %s scope=preliminary_static raw_capture=uncorrected demo_files=synthetic_nominal\n",
      ARM_CALIBRATION_ID);
  for (unsigned sensor = 0; sensor < 2; ++sensor)
    Serial.printf("CAL_COEFFICIENTS %s bias=%.8f,%.8f,%.8f gain=%.10f,%.10f,%.10f\n",
                  sensor ? "elbow" : "wrist", ARM_CAL_BIAS[sensor][0],
                  ARM_CAL_BIAS[sensor][1], ARM_CAL_BIAS[sensor][2], ARM_CAL_GAIN[sensor][0],
                  ARM_CAL_GAIN[sensor][1], ARM_CAL_GAIN[sensor][2]);
  Serial.printf(
      "SENSORS wrist_id=%02x elbow_id=%02x wrist_rate=%02x elbow_rate=%02x wrist_format=%02x elbow_format=%02x\n",
      wrist.reg(0), elbow.reg(0), wrist.reg(0x2c), elbow.reg(0x2c), wrist.reg(0x31),
      elbow.reg(0x31));
  if (mountValidationFs()) {
    Serial.printf(
        "STORAGE total=%u used=%u free=%u\n", (unsigned)LittleFS.totalBytes(),
        (unsigned)LittleFS.usedBytes(),
        (unsigned)(LittleFS.totalBytes() -
                   LittleFS.usedBytes())); /* LittleFS remains mounted for real recording. */
  }
  Serial.printf("CAPTURE_WINDOW pre_us=%lld post_us=%lld trigger=racket_gyro protocol=V5\n",
                (long long)PRE_TRIGGER_US, (long long)POST_TRIGGER_US);
  Serial.println("INFO_END");
}
void listValidationFiles() {
  if (!mountValidationFs())
    return;
  File root = LittleFS.open("/");
  for (File f = root.openNextFile(); f; f = root.openNextFile())
    Serial.printf("FILE %s %u\n", f.name(), (unsigned)f.size());
  root.close(); /* LittleFS remains mounted for real recording. */
  Serial.println("LIST_END");
}
void fillSynthetic() {
  if (!mountValidationFs())
    return;
  // Never overwrite any pre-existing file, including demos from an earlier run.
  File root = LittleFS.open("/");
  for (File f = root.openNextFile(); f; f = root.openNextFile()) {
    String n = f.name();
    if (n.startsWith("DEMO_") || n.startsWith("/DEMO_")) {
      Serial.println("ERROR existing demos; no files changed");
      f.close();
      root.close(); /* LittleFS remains mounted for real recording. */
      return;
    }
  }
  root.close();
  Serial.printf("FILL_BEGIN total=%u used=%u free=%u\n", (unsigned)LittleFS.totalBytes(),
                (unsigned)LittleFS.usedBytes(),
                (unsigned)(LittleFS.totalBytes() - LittleFS.usedBytes()));
  uint32_t completed = 0, failed = 0;
  uint64_t bytes = 0;
  const char *header =
      "swing,wrist_relative_us,elbow_relative_us,wrist_x_raw,wrist_y_raw,wrist_z_raw,wrist_x_g,wrist_y_g,wrist_z_g,wrist_mag_g,wrist_shock_g,wrist_valid,elbow_x_raw,elbow_y_raw,elbow_z_raw,elbow_x_g,elbow_y_g,elbow_z_g,elbow_mag_g,elbow_shock_g,elbow_valid,sync_offset_us,sync_rtt_us,session_id";
  const float frequencies[6] = {20, 30, 40, 80, 120, 180};
  for (unsigned id = 1; id <= 1000; ++id) {
    char name[48];
    snprintf(name, sizeof(name), "/DEMO_SYNTH_V1_%04u.csv", id);
    String temp = String(name) + ".partial";
    File f = LittleFS.open(temp, "w");
    if (!f) {
      failed = id;
      break;
    }
    bool ok = f.println(header) == strlen(header) + 2;
    const float freq = frequencies[(id - 1) % 6], amp = 2.0f + float((id - 1) % 4),
                tau = 0.06f + 0.02f * float((id - 1) % 3);
    for (int i = 0; i < 800 && ok; ++i) {
      int32_t us = -500000 + i * 1250;
      float t = us * 1e-6f;
      float env = t >= 0 ? expf(-t / tau) : 0, phase = 2 * PI * freq * t;
      // Stationary gravity on Z; prescribed oscillations in X and Y.
      float wx = amp * env * sinf(phase), wy = amp * .25f * env * sinf(phase + PI / 4),
            wz = 1;
      float ex = wx * .55f, ey = wy * .55f, ez = 1;
      int16_t wr[3] = {(int16_t)lroundf(wx / .049f), (int16_t)lroundf(wy / .049f),
                       (int16_t)lroundf(wz / .049f)};
      int16_t er[3] = {(int16_t)lroundf(ex / .049f), (int16_t)lroundf(ey / .049f),
                       (int16_t)lroundf(ez / .049f)};
      wx = wr[0] * .049f;
      wy = wr[1] * .049f;
      wz = wr[2] * .049f;
      ex = er[0] * .049f;
      ey = er[1] * .049f;
      ez = er[2] * .049f;
      char row[512];
      int n = snprintf(
          row, sizeof(row),
          "%u,%ld,%ld,%d,%d,%d,%.3f,%.3f,%.3f,%.3f,%.3f,1,%d,%d,%d,%.3f,%.3f,%.3f,%.3f,%.3f,1,0,0,3735928559\n",
          id, (long)us, (long)us, wr[0], wr[1], wr[2], wx, wy, wz,
          sqrtf(wx * wx + wy * wy + wz * wz), sqrtf(wx * wx + wy * wy), er[0], er[1], er[2],
          ex, ey, ez, sqrtf(ex * ex + ey * ey + ez * ez), sqrtf(ex * ex + ey * ey));
      ok = n > 0 && n < (int)sizeof(row) && f.write((const uint8_t *)row, n) == (size_t)n;
      if (i % 64 == 0)
        yield();
    }
    f.flush();
    ok = ok && !f.getWriteError();
    size_t length = f.size();
    f.close();
    if (!ok || !LittleFS.rename(temp, name)) {
      LittleFS.remove(temp);
      failed = id;
      Serial.printf("FILL_STOP incomplete_id=%u discarded=1\n", id);
      break;
    }
    ++completed;
    bytes += length;
    Serial.printf("DEMO_SAVED id=%u bytes=%u frequency_hz=%.0f amplitude_g=%.2f tau_s=%.3f\n",
                  id, (unsigned)length, freq, amp, tau);
  }
  Serial.printf(
      "FILL_END completed=%u failed_id=%u payload_bytes=%llu used=%u total=%u free=%u\n",
      completed, failed, (unsigned long long)bytes, (unsigned)LittleFS.usedBytes(),
      (unsigned)LittleFS.totalBytes(),
      (unsigned)(LittleFS.totalBytes() - LittleFS.usedBytes()));
  /* LittleFS remains mounted for real recording. */
}
void runValidationCommand(String cmd) {
  if (!cmd.length())
    return;
  if (compactCommand(cmd))
    return;
  if (cmd == "INFO")
    validationInfo();
  else if (cmd == "LIST")
    listValidationFiles();
  else if (cmd == "CAPTURE" && !diagnosticActive) {
    diagnosticCount = 0;
    diagnosticStart = esp_timer_get_time() + 100000;
    diagnosticActive = true;
    Serial.println("DIAG_CAPTURE_STARTED 3 seconds");
  } else if (cmd.startsWith("RATE ") && !diagnosticActive) {
    int rate = cmd.substring(5).toInt();
    uint8_t reg = rate == 800 ? 13 : rate == 400 ? 12 : rate == 100 ? 10 : 0;
    if (!reg) {
      Serial.println("ERROR RATE");
      return;
    }
    for (SimpleSensor *s : {&wrist, &elbow}) {
      s->rateRegister = reg;
      s->writeReg(0x2d, 0);
      s->writeReg(0x38, 0);
      s->writeReg(0x2c, reg);
      s->writeReg(0x38, 0x90);
      s->writeReg(0x2d, 8);
      s->periodUs = 1000000 / rate;
      s->lastTime = 0;
      s->history.count = 0;
      s->history.head = 0;
    }
    Serial.printf("RATE_SET %d\n", rate);
  } else if (cmd.startsWith("SELFTEST ") && !diagnosticActive) {
    int enabled = cmd.substring(9).toInt();
    if (enabled != 0 && enabled != 1) {
      Serial.println("ERROR SELFTEST");
      return;
    }
    wrist.formatRegister = elbow.formatRegister = enabled ? 0x8b : 0x0b;
    wrist.writeReg(0x31, enabled ? 0x8b : 0x0b);
    elbow.writeReg(0x31, enabled ? 0x8b : 0x0b);
    Serial.printf("SELFTEST_SET %d\n", enabled);
  } else if (cmd == "FILL")
    Serial.println("Use FILL_COMPACT for compact synthetic storage tests");
  else if (cmd.startsWith("GET ") && !diagnosticActive) {
    String name = cmd.substring(4);
    if (name.indexOf("..") >= 0 || name.indexOf('/') >= 0) {
      Serial.println("ERROR NAME");
      return;
    }
    if (!mountValidationFs())
      return;
    File f = LittleFS.open("/" + name, "r");
    if (!f) { /* LittleFS remains mounted for real recording. */
      Serial.println("ERROR NOT_FOUND");
      return;
    }
    Serial.printf("FILE_BEGIN %s %u\n", name.c_str(), (unsigned)f.size());
    uint8_t buf[512];
    while (f.available()) {
      size_t n = f.read(buf, sizeof(buf));
      Serial.write(buf, n);
      yield();
    }
    f.close(); /* LittleFS remains mounted for real recording. */
    Serial.println("FILE_END");
  } else if (cmd == "R")
    resetSession();
  else
    Serial.println("ERROR UNKNOWN_OR_BUSY");
}
