#include "cJSON.h"
#include "depth_sensor.h"
#include "navigation.h"

#include <math.h>
#include <string.h>

static esp_err_t reply(httpd_req_t *req, cJSON *json) {
  if (!json)
    return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                               "allocation failed");
  char *text = cJSON_PrintUnformatted(json);
  cJSON_Delete(json);
  if (!text)
    return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR,
                               "allocation failed");
  httpd_resp_set_type(req, "application/json");
  esp_err_t err = httpd_resp_sendstr(req, text);
  cJSON_free(text);
  return err;
}

static void add_nullable_pressure(cJSON *json, const depth_snapshot_t *state) {
  if (state->valid) {
    cJSON_AddNumberToObject(json, "pressure_pa", state->pressure_pa);
    cJSON_AddNumberToObject(json, "temperature_c",
                            state->temperature_centi_c / 100.0);
    cJSON_AddNumberToObject(json, "temperature_centi_c",
                            state->temperature_centi_c);
    cJSON_AddNullToObject(json, "temperature_raw");
  } else {
    cJSON_AddNullToObject(json, "pressure_pa");
    cJSON_AddNullToObject(json, "temperature_c");
    cJSON_AddNullToObject(json, "temperature_centi_c");
    cJSON_AddNullToObject(json, "temperature_raw");
  }
}

static void add_prom(cJSON *json, const depth_snapshot_t *state) {
  cJSON *values = cJSON_CreateArray();
  if (!values)
    return;
  for (unsigned i = 0; i < 7; ++i)
    cJSON_AddItemToArray(values, cJSON_CreateNumber(state->prom[i]));
  cJSON_AddItemToObject(json, "prom", values);
}

static esp_err_t depth_get(httpd_req_t *req) {
  depth_snapshot_t state;
  depth_snapshot(&state);
  cJSON *json = cJSON_CreateObject();
  if (!json)
    return reply(req, json);

  char device[13];
  navigation_device_id(device);
  cJSON_AddStringToObject(json, "protocol", "dumbo_depth_v1");
  cJSON_AddStringToObject(json, "transport", "i2c");
  cJSON_AddStringToObject(json, "device_id", device);
  cJSON_AddNumberToObject(json, "boot_id", navigation_board_boot_id());
  cJSON_AddBoolToObject(json, "started", state.started);
  cJSON_AddBoolToObject(json, "valid", state.valid);
  cJSON_AddBoolToObject(json, "zeroed", state.zeroed);
  cJSON_AddBoolToObject(json, "device_ack", state.device_ack);
  cJSON_AddBoolToObject(json, "prom_valid", state.prom_valid);
  cJSON_AddStringToObject(json, "model", depth_model_name(state.model));
  if (state.age_ms == UINT64_MAX)
    cJSON_AddNullToObject(json, "age_ms");
  else
    cJSON_AddNumberToObject(json, "age_ms", (double)state.age_ms);
  add_nullable_pressure(json, &state);

  if (state.valid && state.zeroed) {
    cJSON_AddNumberToObject(json, "depth_m", state.depth_m);
    cJSON_AddNumberToObject(json, "depth_cm", state.depth_m * 100.0);
  } else {
    cJSON_AddNullToObject(json, "depth_m");
    cJSON_AddNullToObject(json, "depth_cm");
  }
  if (state.zeroed)
    cJSON_AddNumberToObject(json, "surface_pa", state.surface_pa);
  else
    cJSON_AddNullToObject(json, "surface_pa");

  cJSON_AddNumberToObject(json, "i2c_address", state.i2c_address);
  cJSON_AddNumberToObject(json, "scl_hz", state.scl_hz);
  cJSON_AddNumberToObject(json, "i2c_sda_gpio", 44);
  cJSON_AddNumberToObject(json, "i2c_scl_gpio", 43);
  cJSON_AddNumberToObject(json, "prom_crc_read", state.prom_crc_read);
  cJSON_AddNumberToObject(json, "prom_crc_calculated",
                          state.prom_crc_calculated);
  add_prom(json, &state);
  if (state.age_ms != UINT64_MAX)
    cJSON_AddNumberToObject(json, "sample_time_ms", (double)state.sample_time_ms);
  else
    cJSON_AddNullToObject(json, "sample_time_ms");
  if (state.age_ms != UINT64_MAX)
    cJSON_AddNumberToObject(json, "sample_time_us", (double)state.sample_time_us);
  else
    cJSON_AddNullToObject(json, "sample_time_us");
  if (state.sample_interval_us && state.valid)
    cJSON_AddNumberToObject(json, "sample_interval_us", (double)state.sample_interval_us);
  else
    cJSON_AddNullToObject(json, "sample_interval_us");
  if (state.measured_rate_hz > 0)
    cJSON_AddNumberToObject(json, "measured_rate_hz", state.measured_rate_hz);
  else
    cJSON_AddNullToObject(json, "measured_rate_hz");
  cJSON_AddNumberToObject(json, "missed_sample_slots", state.missed_sample_slots);
  cJSON_AddNumberToObject(json, "i2c_errors", state.i2c_errors);
  cJSON_AddNumberToObject(json, "bus_resets", state.bus_resets);
  cJSON_AddNumberToObject(json, "read_retries", state.read_retries);
  cJSON_AddNumberToObject(json, "recovered_reads", state.recovered_reads);
  cJSON_AddNumberToObject(json, "sensor_reinitializations", state.sensor_reinitializations);
  cJSON_AddNumberToObject(json, "max_sample_gap_us", (double)state.max_sample_gap_us);
  cJSON_AddBoolToObject(json, "recovering", state.recovering);
  cJSON_AddNumberToObject(json, "transfer_timeout_ms", 10);
  cJSON_AddNumberToObject(json, "sample_count", state.sample_count);
  cJSON_AddNumberToObject(json, "consecutive_errors",
                          state.consecutive_errors);
  cJSON_AddNumberToObject(json, "last_period_ms", state.last_period_ms);
  cJSON_AddNumberToObject(json, "min_period_ms", state.min_period_ms);
  cJSON_AddNumberToObject(json, "max_period_ms", state.max_period_ms);
  cJSON_AddNumberToObject(json, "last_error", state.last_error);
  cJSON_AddStringToObject(json, "last_error_name",
                          esp_err_to_name(state.last_error));
  cJSON_AddNumberToObject(json, "last_fault_us", (double)state.last_fault_us);
  cJSON_AddStringToObject(json, "last_fault_stage", depth_stage_name(state.last_fault_stage));
  cJSON_AddStringToObject(json, "last_fault_error", esp_err_to_name(state.last_fault_error));
  cJSON_AddStringToObject(json, "last_error_stage",
                          depth_stage_name(state.last_error_stage));
  if (state.idle_sda >= 0)
    cJSON_AddNumberToObject(json, "idle_sda", state.idle_sda);
  else
    cJSON_AddNullToObject(json, "idle_sda");
  if (state.idle_scl >= 0)
    cJSON_AddNumberToObject(json, "idle_scl", state.idle_scl);
  else
    cJSON_AddNullToObject(json, "idle_scl");
  cJSON_AddNumberToObject(json, "density_kg_m3", state.config.rho);
  cJSON_AddNumberToObject(json, "rho", state.config.rho);
  cJSON_AddNumberToObject(json, "rate_hz", state.config.rate_hz);
  static const int rates[] = {5, 10, DEPTH_MEDIUM_RATE_HZ, DEPTH_FAST_RATE_HZ};
  cJSON_AddItemToObject(json, "rate_hz_options",
                        cJSON_CreateIntArray(rates, sizeof(rates) / sizeof(rates[0])));
  cJSON_AddNumberToObject(json, "timeout_ms", state.config.timeout_ms);
  return reply(req, json);
}

static bool read_number(const cJSON *json, const char *key, double min,
                        double max, double *out) {
  const cJSON *item = cJSON_GetObjectItemCaseSensitive(json, key);
  if (!item)
    return true;
  if (!cJSON_IsNumber(item) || !isfinite(item->valuedouble) ||
      item->valuedouble < min || item->valuedouble > max)
    return false;
  *out = item->valuedouble;
  return true;
}

static bool allowed_keys(const cJSON *json, bool config) {
  static const char *common[] = {"action", "device_id", "boot_id"};
  static const char *options[] = {"rate_hz", "density_kg_m3", "rho",
                                  "timeout_ms"};
  for (const cJSON *item = json->child; item; item = item->next) {
    if (!item->string)
      return false;
    bool allowed = false;
    for (size_t i = 0; i < sizeof(common) / sizeof(common[0]); ++i)
      if (!strcmp(item->string, common[i]))
        allowed = true;
    if (config) {
      for (size_t i = 0; i < sizeof(options) / sizeof(options[0]); ++i)
        if (!strcmp(item->string, options[i]))
          allowed = true;
    }
    if (!allowed)
      return false;
    for (const cJSON *other = item->next; other; other = other->next)
      if (other->string && !strcmp(item->string, other->string))
        return false;
  }
  return true;
}

static bool identity_matches(const cJSON *json) {
  uint32_t boot = navigation_board_boot_id();
  if (!boot)
    return false;
  char device[13];
  navigation_device_id(device);
  const cJSON *id = cJSON_GetObjectItemCaseSensitive(json, "device_id");
  const cJSON *boot_id = cJSON_GetObjectItemCaseSensitive(json, "boot_id");
  if (id && (!cJSON_IsString(id) || strcmp(id->valuestring, device)))
    return false;
  if (boot_id &&
      (!cJSON_IsNumber(boot_id) || boot_id->valuedouble != (double)boot))
    return false;
  return true;
}

static bool read_config(const cJSON *json, depth_config_t *cfg) {
  double rate = cfg->rate_hz, density = cfg->rho;
  double timeout = cfg->timeout_ms, legacy_density = density;
  if (!read_number(json, "rate_hz", 5, DEPTH_FAST_RATE_HZ, &rate) ||
      !read_number(json, "density_kg_m3", 100, 3000, &density) ||
      !read_number(json, "rho", 100, 3000, &legacy_density) ||
      !read_number(json, "timeout_ms", 200, 60000, &timeout))
    return false;
  bool canonical_density =
      cJSON_GetObjectItemCaseSensitive(json, "density_kg_m3") != NULL;
  bool has_rho = cJSON_GetObjectItemCaseSensitive(json, "rho") != NULL;
  if (canonical_density && has_rho && density != legacy_density)
    return false;
  if (!canonical_density && has_rho)
    density = legacy_density;
  if (floor(rate) != rate || floor(timeout) != timeout ||
      !depth_rate_supported((unsigned)rate))
    return false;
  *cfg = (depth_config_t){(unsigned)rate, (float)density, (unsigned)timeout};
  return true;
}

static esp_err_t depth_post(httpd_req_t *req) {
  if (!req->content_len || req->content_len > 512)
    return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "invalid body size");
  char body[513];
  size_t pos = 0;
  while (pos < req->content_len) {
    int n = httpd_req_recv(req, body + pos, req->content_len - pos);
    if (n <= 0)
      return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST,
                                 "body read failed");
    pos += (size_t)n;
  }
  if (memchr(body, '\0', pos))
    return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "invalid JSON");
  body[pos] = '\0';
  cJSON *json = cJSON_ParseWithOpts(body, NULL, true);
  if (!cJSON_IsObject(json)) {
    cJSON_Delete(json);
    return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "invalid JSON");
  }
  const cJSON *action = cJSON_GetObjectItemCaseSensitive(json, "action");
  bool config =
      cJSON_IsString(action) && !strcmp(action->valuestring, "config");
  bool zero = cJSON_IsString(action) && !strcmp(action->valuestring, "zero");
  depth_snapshot_t state;
  depth_snapshot(&state);
  esp_err_t err = ESP_ERR_INVALID_ARG;
  if (state.started && (config || zero) && allowed_keys(json, config) &&
      identity_matches(json)) {
    if (zero)
      err = depth_zero();
    else {
      depth_config_t next = state.config;
      if (read_config(json, &next))
        err = depth_configure(&next);
    }
  }
  cJSON_Delete(json);
  if (err != ESP_OK)
    return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST,
                               "invalid request, identity or state");
  return depth_get(req);
}

esp_err_t depth_http_register(httpd_handle_t server) {
  const httpd_uri_t get_route = {
      .uri = "/api/depth", .method = HTTP_GET, .handler = depth_get};
  const httpd_uri_t post_route = {
      .uri = "/api/depth", .method = HTTP_POST, .handler = depth_post};
  esp_err_t err = httpd_register_uri_handler(server, &get_route);
  if (err == ESP_OK) {
    err = httpd_register_uri_handler(server, &post_route);
    if (err != ESP_OK)
      httpd_unregister_uri_handler(server, "/api/depth", HTTP_GET);
  }
  return err;
}
