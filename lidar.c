#include <webots/distance_sensor.h>
#include <webots/lidar.h>
#include <webots/motor.h>
#include <webots/robot.h>
#include <png.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>

#define TIME_STEP 32
#define LEFT 0
#define RIGHT 1
#define SAVE_INTERVAL_SEC 1        // cada segundo
#define MAP_SIZE 500
#define MAP_SCALE 5.0
#define SAVE_PATH "/home/smenaq/Documents/UNSA/robotica/webot_map/"
#define MAX_MAPS 10                // solo los primeros 10 mapas

typedef struct {
  float x, y;
} Point2D;

#define MAX_POINTS 1000000
Point2D point_buffer[MAX_POINTS];
int point_count_total = 0;

void save_png(const char *filename, unsigned char *data, int width, int height) {
  FILE *fp = fopen(filename, "wb");
  if (!fp) {
    fprintf(stderr, "❌ No se pudo abrir %s para escritura\n", filename);
    return;
  }

  png_structp png_ptr = png_create_write_struct(PNG_LIBPNG_VER_STRING, NULL, NULL, NULL);
  png_infop info_ptr = png_create_info_struct(png_ptr);
  if (setjmp(png_jmpbuf(png_ptr))) {
    fprintf(stderr, "❌ Error al escribir PNG\n");
    fclose(fp);
    return;
  }

  png_init_io(png_ptr, fp);
  png_set_IHDR(png_ptr, info_ptr, width, height, 8, PNG_COLOR_TYPE_RGB,
               PNG_INTERLACE_NONE, PNG_COMPRESSION_TYPE_DEFAULT, PNG_FILTER_TYPE_DEFAULT);
  png_write_info(png_ptr, info_ptr);

  for (int y = 0; y < height; y++)
    png_write_row(png_ptr, data + y * width * 3);

  png_write_end(png_ptr, NULL);
  fclose(fp);
  png_destroy_write_struct(&png_ptr, &info_ptr);
}

void generate_map_image(int map_index) {
  unsigned char *image = calloc(MAP_SIZE * MAP_SIZE * 3, sizeof(unsigned char));
  if (!image) return;

  memset(image, 0, MAP_SIZE * MAP_SIZE * 3);

  int cx = MAP_SIZE / 2;
  int cy = MAP_SIZE / 2;

  for (int i = 0; i < point_count_total; ++i) {
    int px = (int)(cx + point_buffer[i].x * MAP_SCALE);
    int py = (int)(cy - point_buffer[i].y * MAP_SCALE);
    if (px >= 0 && px < MAP_SIZE && py >= 0 && py < MAP_SIZE) {
      int idx = (py * MAP_SIZE + px) * 3;
      image[idx] = 255;
      image[idx + 1] = 255;
      image[idx + 2] = 255;
    }
  }

  char filename[512];
  sprintf(filename, "%smap_%d.png", SAVE_PATH, map_index);
  save_png(filename, image, MAP_SIZE, MAP_SIZE);
  printf("🗺️  Imagen de mapa guardada en: %s\n", filename);

  free(image);
  point_count_total = 0;
}

int main(int argc, char **argv) {
  wb_robot_init();

  WbDeviceTag lidar = wb_robot_get_device("lidar");
  wb_lidar_enable(lidar, TIME_STEP);
  wb_lidar_enable_point_cloud(lidar);

  WbDeviceTag us[2];
  double us_values[2];
  us[LEFT] = wb_robot_get_device("us0");
  us[RIGHT] = wb_robot_get_device("us1");
  for (int i = 0; i < 2; ++i)
    wb_distance_sensor_enable(us[i], TIME_STEP);

  WbDeviceTag left_motor = wb_robot_get_device("left wheel motor");
  WbDeviceTag right_motor = wb_robot_get_device("right wheel motor");
  wb_motor_set_position(left_motor, INFINITY);
  wb_motor_set_position(right_motor, INFINITY);
  wb_motor_set_velocity(left_motor, 0.0);
  wb_motor_set_velocity(right_motor, 0.0);

  double coefficients[2][2] = {{12.0, -6.0}, {-10.0, 8.0}};
  double base_speed = 6.0;
  double speed[2];

  int step_counter = 0;
  int map_index = 1;
  int steps_per_save = (int)((SAVE_INTERVAL_SEC * 1000) / TIME_STEP);

  while (wb_robot_step(TIME_STEP) != -1) {
    for (int i = 0; i < 2; ++i)
      us_values[i] = wb_distance_sensor_get_value(us[i]);

    for (int i = 0; i < 2; ++i) {
      speed[i] = 0.0;
      for (int k = 0; k < 2; ++k)
        speed[i] += us_values[k] * coefficients[i][k];
    }

    wb_motor_set_velocity(left_motor, base_speed + speed[LEFT]);
    wb_motor_set_velocity(right_motor, base_speed + speed[RIGHT]);

    int n_points = wb_lidar_get_number_of_points(lidar);
    const WbLidarPoint *points = wb_lidar_get_point_cloud(lidar);

    for (int i = 0; i < n_points && point_count_total < MAX_POINTS; ++i) {
      point_buffer[point_count_total].x = points[i].x;
      point_buffer[point_count_total].y = points[i].y;
      point_count_total++;
    }

    // guardar cada segundo
    if (++step_counter >= steps_per_save) {
      generate_map_image(map_index++);
      step_counter = 0;

      if (map_index > MAX_MAPS) {
        printf("✅ Captura finalizada tras %d segundos.\n", MAX_MAPS);
        break;
      }
    }
  }

  wb_robot_cleanup();
  return 0;
}
