#include "cJSON.h"
#include "depth_sensor.h"
#include "test_depth_sdk.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>
static depth_snapshot_t state = {
    .started = true, .age_ms = UINT64_MAX, .i2c_address = 0x76,
    .scl_hz = 100000, .config = {.rate_hz = 10, .rho = 1000.0f,
                                 .timeout_ms = 1000}};
static uint32_t boot = 17;
void depth_snapshot(depth_snapshot_t *out) { *out = state; }
esp_err_t depth_zero(void) {
  return state.valid ? ESP_OK : ESP_ERR_INVALID_STATE;
}
esp_err_t depth_configure(const depth_config_t *cfg) {
  state.config = *cfg;
  return ESP_OK;
}
const char *esp_err_to_name(esp_err_t err) { (void)err; return "test_error"; }
const char *depth_model_name(depth_model_t model) {
  (void)model;
  return "test_model";
}
const char *depth_stage_name(depth_stage_t stage) {
  (void)stage;
  return "none";
}
uint32_t navigation_board_boot_id(void) { return boot; }
void navigation_device_id(char out[13]) { memcpy(out, "fixture00001", 13); }
int httpd_req_recv(httpd_req_t *req, char *buf, size_t n) {
  if (n > 7)
    n = 7;
  memcpy(buf, req->body + req->offset, n);
  req->offset += n;
  return (int)n;
}
esp_err_t httpd_resp_sendstr(httpd_req_t *req, const char *s) {
  snprintf(req->response, sizeof(req->response), "%s", s);
  return ESP_OK;
}
esp_err_t httpd_resp_send_err(httpd_req_t *req, int status, const char *s) {
  req->status = status;
  httpd_resp_sendstr(req, s);
  return ESP_FAIL;
}
esp_err_t httpd_resp_set_type(httpd_req_t *req, const char *s) {
  (void)req;
  (void)s;
  return ESP_OK;
}
esp_err_t httpd_register_uri_handler(httpd_handle_t server,
                                     const httpd_uri_t *route) {
  (void)server;
  (void)route;
  return ESP_OK;
}
esp_err_t httpd_unregister_uri_handler(httpd_handle_t server, const char *uri,
                                       int method) {
  (void)server;
  (void)uri;
  (void)method;
  return ESP_OK;
}
#include "../main/depth_http.c"
static httpd_req_t request(const char *body) {
  return (httpd_req_t){
      .body = body, .content_len = strlen(body), .status = 200};
}
static void reject(const char *body) {
  httpd_req_t req = request(body);
  assert(depth_post(&req) == ESP_FAIL && req.status == 400);
}
int main(void) {
  httpd_req_t req = request("");
  assert(depth_get(&req) == ESP_OK);
  assert(strstr(req.response, "\"protocol\":\"dumbo_depth_v1\""));
  assert(strstr(req.response, "\"transport\":\"i2c\""));
  assert(strstr(req.response, "\"device_id\":\"fixture00001\""));
  assert(strstr(req.response, "\"boot_id\":17"));
  assert(strstr(req.response, "\"age_ms\":null"));
  assert(strstr(req.response, "\"depth_m\":null"));
  assert(strstr(req.response, "\"depth_cm\":null"));
  assert(strstr(req.response, "\"i2c_address\":118"));
  assert(strstr(req.response, "\"rate_hz_options\":[5,10,20,50]"));
  assert(strstr(req.response, "\"sample_time_ms\":null"));
  req = request("{\"action\":\"config\",\"device_id\":\"fixture00001\",\"boot_"
                "id\":17,\"rate_hz\":5,\"timeout_ms\":500,\"density_kg_m3\":1025}");
  assert(depth_post(&req) == ESP_OK && state.config.rate_hz == 5 &&
         state.config.timeout_ms == 500 && state.config.rho == 1025);
  req = request("{\"action\":\"config\",\"rho\":1000}");
  assert(depth_post(&req) == ESP_OK && state.config.rho == 1000);
  req = request("{\"action\":\"config\",\"rate_hz\":20}");
  assert(depth_post(&req) == ESP_OK && state.config.rate_hz == 20);
  req = request("{\"action\":\"config\",\"rate_hz\":50}");
  assert(depth_post(&req) == ESP_OK && state.config.rate_hz == 50);
  reject("{\"action\":\"config\",\"rate_hz\":49}");
  reject("{\"action\":\"config\",\"rate_hz\":50.5}");
  reject("{\"action\":\"config\",\"baud_rate\":19200}");
  reject("{\"action\":\"config\",\"rate_hz\":12}");
  reject("{\"action\":\"config\",\"timeout_ms\":100}");
  reject("{\"action\":\"config\",\"rho\":1000,\"density_kg_m3\":1025}");
  reject("{\"action\":\"config\",\"bogus\":1}");
  reject("{\"action\":\"zero\",\"rate_hz\":10}");
  reject("{\"action\":\"config\",\"rate_hz\":10,\"rate_hz\":5}");
  reject("{\"action\":\"config\"} trailing");
  reject("{\"action\":\"config\",\"device_id\":\"wrong\"}");
  reject("{\"action\":\"config\",\"boot_id\":18}");
  state.started = false;
  reject("{\"action\":\"config\"}");
  state.started = true;
  boot = 0;
  reject("{\"action\":\"config\"}");
  boot = 17;
  state.valid = true;
  state.age_ms = 10;
  state.sample_time_ms = 12345;
  req = request("{\"action\":\"zero\"}");
  assert(depth_post(&req) == ESP_OK);
  assert(strstr(req.response, "\"sample_time_ms\":12345"));
  puts("depth HTTP OK");
}
