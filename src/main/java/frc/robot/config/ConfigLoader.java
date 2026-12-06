package frc.robot.config;

import java.io.IOException;
import java.nio.file.Files;

import org.wpilib.system.Filesystem;

import io.avaje.jsonb.Jsonb;

public final class ConfigLoader {
  // Reuse a single Jsonb instance across the entire robot
  private static final Jsonb JSONB = Jsonb.builder().build();

  private ConfigLoader() {}

  public static <T> T load(String deployRelativePath, Class<T> type) {
    var path = Filesystem.getDeployDirectory().toPath().resolve(deployRelativePath);
    try (var reader = Files.newBufferedReader(path)) {
      return JSONB.type(type).fromJson(reader);
    } catch (IOException e) {
      throw new RuntimeException("Failed to load JSON config: " + deployRelativePath, e);
    }
  }
}
