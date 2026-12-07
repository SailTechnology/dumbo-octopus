#pragma once
#include <stddef.h>
#include "esp_err.h"
typedef struct {int content_len; size_t at; const char *body; int status; char response[8192];} httpd_req_t;
typedef void *httpd_handle_t;
typedef struct {const char *uri;int method;esp_err_t (*handler)(httpd_req_t *);} httpd_uri_t;
enum {HTTP_GET,HTTP_POST};
int httpd_req_recv(httpd_req_t *,char *,size_t);
esp_err_t httpd_resp_set_type(httpd_req_t *,const char *);
esp_err_t httpd_resp_set_hdr(httpd_req_t *,const char *,const char *);
esp_err_t httpd_resp_set_status(httpd_req_t *,const char *);
esp_err_t httpd_resp_sendstr(httpd_req_t *,const char *);
esp_err_t httpd_register_uri_handler(httpd_handle_t,const httpd_uri_t *);
