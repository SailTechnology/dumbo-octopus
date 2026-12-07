#include "navigation.h"
#include "esp_heap_caps.h"
#include <errno.h>
#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stddef.h>

_Static_assert(sizeof(navigation_frame_t)==128 && offsetof(navigation_frame_t, timebase_scale)==48 && offsetof(navigation_frame_t, attitude_quaternion)==108, "IMU wire layout changed");
_Static_assert(__BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__, "IMU wire format requires little endian");

static void wire_u32(unsigned char *p, uint32_t v) { memcpy(p,&v,4); }
static void wire_u64(unsigned char *p, uint64_t v) { memcpy(p,&v,8); }

// Compact row arrays avoid thousands of cJSON allocations at 800 Hz. Column
// names and units are explicit and versioned; no host receive time is a sample.
static esp_err_t nav_frames_get(httpd_req_t *req)
{
    char query[96] = {0}, cursor[24] = "0", limit_text[8] = "128", tail_text[4] = "0", format[12] = "json", *end;
    if (httpd_req_get_url_query_len(req) >= sizeof(query))
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Query too long");
    httpd_req_get_url_query_str(req, query, sizeof(query));
    httpd_query_key_value(query, "after", cursor, sizeof(cursor));
    httpd_query_key_value(query, "limit", limit_text, sizeof(limit_text));
    httpd_query_key_value(query, "tail", tail_text, sizeof(tail_text));
    httpd_query_key_value(query, "format", format, sizeof(format));
    const bool binary = !strcmp(format,"binary");
    if (!binary && strcmp(format,"json")) return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid format");
    errno = 0; uint64_t after = strtoull(cursor, &end, 10);
    if (errno || !cursor[0] || *end || cursor[0]=='-' || after >= UINT64_MAX)
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid cursor");
    errno = 0; unsigned long limit = strtoul(limit_text, &end, 10);
    if (errno || !limit_text[0] || *end || limit < 1 || limit > NAVIGATION_STREAM_BATCH || (!binary && limit > 128) ||
        (strcmp(tail_text, "0") && strcmp(tail_text, "1")))
        return httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid limit or tail");
    navigation_frame_t *frames = heap_caps_malloc(limit*sizeof(*frames), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    char *buffer = heap_caps_malloc(binary ? 80+128*limit : 8192, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!frames || !buffer) {
        free(frames); free(buffer);
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Out of memory");
    }
    navigation_stream_info_t info;
    size_t count = navigation_frames(after, !strcmp(tail_text,"1"), frames, limit, &info);
    char device[13]; navigation_device_id(device);
    if (binary) {
        // Versioned little-endian header + fixed-size rows, one Content-Length
        // response. Avoid float printf and per-chunk TCP latency at 800 Hz.
        memset(buffer,0,80+128*count);
        unsigned char *h=(unsigned char *)buffer;
        memcpy(h,"IMU1",4); h[4]=1; h[6]=80; h[8]=128; h[10]=(unsigned char)count;
        h[11]=(unsigned char)(count>>8);
        wire_u32(h+12,(info.available?1u:0u)|(info.sensor_ready?2u:0u)|(after>info.latest_seq?4u:0u));
        wire_u32(h+16,info.board_boot_id); wire_u32(h+20,info.clock_epoch);
        wire_u64(h+24,info.board_now_us); wire_u64(h+32,info.oldest_seq);
        wire_u64(h+40,info.latest_seq); wire_u64(h+48,info.lost);
        wire_u32(h+56,NAVIGATION_STREAM_CAPACITY); memcpy(h+60,device,12);
        // Do not transmit unspecified C padding (last 4 bytes stay zero).
        for (size_t i=0;i<count;++i) memcpy(buffer+80+128*i,&frames[i],124);
        httpd_resp_set_type(req,"application/octet-stream");
        httpd_resp_set_hdr(req,"Cache-Control","no-store");
        esp_err_t err=httpd_resp_send(req,buffer,80+128*count);
        free(frames); free(buffer); return err;
    }
    size_t used = snprintf(buffer, 8192,
        "{\"schema\":1,\"device_id\":\"%s\",\"board_boot_id\":%" PRIu32 ",\"clock_epoch\":%" PRIu32
        ",\"board_now_us\":%" PRIu64 ",\"available\":%s,\"sensor_ready\":%s,\"capacity\":%u,"
        "\"oldest_seq\":%" PRIu64 ",\"latest_seq\":%" PRIu64 ",\"lost\":%" PRIu64 ",\"cursor_ahead\":%s,"
        "\"timebase\":\"esp_timer_us\",\"timestamp_kind\":\"sensor_affine_to_fifo_read_completion\","
        "\"fixed_latency_calibrated\":false,\"gyro_bias_subtracted\":false,"
        "\"columns\":[\"seq\",\"clock_epoch\",\"sensor_time_us\",\"board_time_us\",\"fifo_read_us\","
        "\"dt_us\",\"timebase_scale\",\"timebase_rms_us\",\"flags\",\"calibration_revision\","
        "\"accel_mps2\",\"gyro_rps\",\"raw_accel_mps2\",\"raw_gyro_rps\",\"attitude_quaternion\"],\"frames\":[",
        device, info.board_boot_id, info.clock_epoch, info.board_now_us, info.available?"true":"false",
        info.sensor_ready?"true":"false", NAVIGATION_STREAM_CAPACITY,
        info.oldest_seq, info.latest_seq, info.lost, after>info.latest_seq?"true":"false");
    httpd_resp_set_type(req,"application/json");
    httpd_resp_set_hdr(req,"Cache-Control","no-store");
    esp_err_t err = ESP_OK;
    for (size_t i=0; i<count && err==ESP_OK; ++i) {
        if (used > 6500) { err = httpd_resp_send_chunk(req,buffer,used); used = 0; }
        if (err != ESP_OK) break;
        const navigation_frame_t *f=&frames[i];
        int n = snprintf(buffer+used,8192-used,
            "%s[%" PRIu64 ",%" PRIu32 ",%" PRIu64 ",%" PRIu64 ",%" PRIu64 ",%" PRIu32
            ",%.10g,%.5g,%" PRIu32 ",%" PRIu32 ",[%.8g,%.8g,%.8g],[%.8g,%.8g,%.8g],"
            "[%.8g,%.8g,%.8g],[%.8g,%.8g,%.8g],[%.8g,%.8g,%.8g,%.8g]]",
            i?",":"", f->seq,f->clock_epoch,f->sensor_time_us,f->board_time_us,f->fifo_read_us,
            f->dt_us,f->timebase_scale,f->timebase_rms_us,f->flags,f->calibration_revision,
            f->accel_mps2[0],f->accel_mps2[1],f->accel_mps2[2],
            f->gyro_rps[0],f->gyro_rps[1],f->gyro_rps[2],
            f->raw_accel_mps2[0],f->raw_accel_mps2[1],f->raw_accel_mps2[2],
            f->raw_gyro_rps[0],f->raw_gyro_rps[1],f->raw_gyro_rps[2],
            f->attitude_quaternion[0],f->attitude_quaternion[1],f->attitude_quaternion[2],f->attitude_quaternion[3]);
        if (n<0 || (size_t)n>=8192-used) { err = ESP_FAIL; break; }
        used += n;
    }
    if (err==ESP_OK) { memcpy(buffer+used,"]}",2); used+=2; err=httpd_resp_send_chunk(req,buffer,used); }
    if (err==ESP_OK) err=httpd_resp_send_chunk(req,NULL,0);
    free(frames); free(buffer); return err;
}

esp_err_t navigation_http_register(httpd_handle_t server)
{
    const httpd_uri_t route={.uri="/api/nav/frames",.method=HTTP_GET,.handler=nav_frames_get};
    return httpd_register_uri_handler(server,&route);
}
