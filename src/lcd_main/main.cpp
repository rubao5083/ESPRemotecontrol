/*****************************************************************************
 * | File        :   main.cpp  (lcd_main)
 * | Function    :   Firmware for the Waveshare ESP32-S3 Touch LCD 4.3"
 * |                 "ESPRemotecontrol" - touchscreen UI to remotely switch
 * |                 4 auxiliary relay channels on another ESP32 module over
 * |                 ESP-NOW, plus a tilt (pitch/roll) readout from the
 * |                 MPU6050 mounted on the relay module (received over ESP-NOW).
 * |
 * | Tres telas, navegadas por gesto de arrastar (swipe):
 * |   - Tela principal: botoes dos reles + inclinacao resumida.
 * |   - Painel (deslizar para a esquerda): HUD com velocidade, conta-giros em
 * |     arco (RPM), 8 mostradores (temp. motor, carga, MAP, consumo, temp.
 * |     cambio, combustivel, roll e pitch calibrados) e barra de status. Layout
 * |     inspirado em github.com/ihmSelbst/ESP32-OBD-Display, reimplementado.
 * |   - Tela OBD-II (deslizar para a esquerda): indicador de atitude (roll/
 * |     pitch reais do MPU6050 da placa de reles, com fotos da Trailblazer
 * |     e linha laranja que giram sobre uma escala fixa) e um
 * |     placeholder de bussola (sem sensor - precisa de magnetometro externo,
 * |     nao instalado, ver CLAUDE.md). Nao ha mais mostradores de
 * |     "Temp. motor"/"Temp. cambio" aqui (removidos - a temperatura do
 * |     motor continua real e aparece nas telas Painel e Info OBD-II).
 * |   - Tela OBD-II - Informacoes gerais (deslizar para a esquerda de novo):
 * |     parametros mais comuns em HUDs OBD-II comerciais (velocidade, RPM,
 * |     temperatura do motor, tensao da bateria, consumo estimado, carga do
 * |     motor, MAP e nivel de combustivel) + botao Conectar/Desconectar que
 * |     liga/desliga a conexao Bluetooth Classico da placa de reles com o
 * |     ELM327 (MsgType::ObdControl). Tambem tem o botao "Carro no plano":
 * |     guarda a inclinacao atual (roll/pitch) como nivelado (offset
 * |     persistido na NVS) e os medidores da 2a tela passam a mostrar a
 * |     inclinacao relativa a esse offset (valores brutos nao sao zerados).
 * |   - Tela de DTCs - codigos de falha (deslizar para a esquerda de novo):
 * |     mostra status do MIL (luz de check engine) e a lista de codigos
 * |     armazenados/pendentes (Modo 03/07), com botoes "Ler DTCs" e "Limpar
 * |     codigos" (Modo 04) que pedem a operacao a placa de reles via
 * |     MsgType::DtcControl - resultado chega por MsgType::DtcData. Leitura
 * |     sob demanda (nao fica repetindo sozinha), ja que e mais lenta que o
 * |     ciclo normal de telemetria.
 * |
 * | Indicador de bateria (icone no canto superior direito das 4 telas):
 * |   percentual da LiPo do CONECTOR DA PLACA (nao confundir com a "tensao
 * |   da bateria" do veiculo, acima, que vem do PID OBD-II 0142). Depende de
 * |   um INA219 EXTERNO ligado na LiPo via o terminal I2C da placa - o
 * |   chip gerenciador de carga onboard (CS8501) nao expoe a tensao da
 * |   bateria para nenhum GPIO (ver lib/battery_ina219/battery.h). Mostra
 * |   "sem sensor" ate essa fiacao ser feita.
 * |
 * | NOT implemented yet (future phases, see README.md):
 * |   - Magnetic compass heading (needs an external magnetometer module)
 ******************************************************************************/

#include <Arduino.h>
#include <string.h>
#include <math.h>
#include <Preferences.h>
#include <lvgl.h>
#include "rgb_lcd_port.h"
#include "lvgl_port.h"
#include "touch.h"
#include "gt911.h"
#include "battery.h"
#include "espnow_link.h"
#include "vehicle_attitude_assets.h"
#if LCD_RGB_DIAGNOSTICS
#include "rgb_driver/rgb_diagnostics.h"
#include "esp_timer.h"
#endif

using namespace remote_link;

// ======================= Configuration ====================================

// Shared secret used to derive the ESP-NOW encryption key.
// MUST be identical to the one used in src/relay_main/main.cpp.
static const char *PAIRING_KEY = "ALTERE-ESTA-CHAVE-0001";

// Fixed 2.4GHz Wi-Fi channel used by both devices for ESP-NOW (1-13).
static const uint8_t WIFI_CHANNEL = 6;

static const uint32_t LINK_TIMEOUT_MS     = 8000;  // no status from relay -> "offline"
static const uint32_t HEARTBEAT_INTERVAL_MS = 2000;
// Carga da bateria nao precisa de atualizacao rapida - a leitura
// vem de um INA219 externo (ver lib/battery_ina219/battery.h) ligado na
// bateria LiPo do conector da placa.
static const uint32_t BATTERY_UPDATE_INTERVAL_MS = 5000;
#if LCD_RGB_DIAGNOSTICS
static const uint32_t RGB_DIAGNOSTICS_INTERVAL_MS = 5000;
static esp_lcd_panel_handle_t s_diag_panel = NULL;
#endif

static const char *kChannelLabels[kRelayChannels] = {
    "AUX 1", "AUX 2", "AUX 3", "AUX 4"
};

// Faixas dos medidores (gauges) da tela OBD-II.
static const float kTiltRangeDeg = ATTITUDE_SCALE_MAX_DEG;

// Limiar visual da tabela fornecida pelo usuario, nao um limite seguro ou
// especificacao comprovada do veiculo. As constantes tambem geram as escalas.
static const float kTiltRollCautionDeg = ATTITUDE_ROLL_CAUTION_DEG;
static const float kTiltRollDangerDeg = ATTITUDE_ROLL_DANGER_DEG;
static const float kTiltPitchCautionDeg = ATTITUDE_PITCH_CAUTION_DEG;
static const float kTiltPitchDangerDeg = ATTITUDE_PITCH_DANGER_DEG;

// Convencao de sinal: roll_deg positivo = lado
// direito do carro mais baixo (tombando p/ a direita); pitch_deg positivo =
// subindo (nariz/frente do carro para cima). kAttitudeRollSign/
// kAttitudePitchSign convertem esses sinais fisicos no sentido de giro do
// LVGL (horario positivo). A vista frontal inverte a esquerda/direita e a
// foto lateral aponta para a esquerda.
static const int kAttitudeRollSign = -1;
static const int kAttitudePitchSign = 1;

// Tela de painel (HUD): arco de RPM elipitico de 240 graus (de 150 a 390)
// e 8 mostradores laterais. kDashRpmMax assume motor diesel (fim de escala
// 5000 rpm); as faixas de cor (azul/verde/laranja/vermelho) seguem abaixo.
static const int kDashCx = 400, kDashCy = 268;
static const float kDashRx = 170.0f, kDashRy = 118.0f;
static const int kDashRpmMax = 5000;
static const int kDashRpmZoneEnd[4] = {1000, 3500, 4300, 5000};
static const int kDashTileCount = 8;
static const int kDashTileW = 195, kDashTileH = 78, kDashTileGap = 8;
static const int kDashTileTop = 70;

// ======================= State =============================================

static uint8_t s_relay_mac[6] = {0};
static bool s_paired = false;
static uint8_t s_ui_mask = 0; // last known/desired relay states shown on screen
static volatile uint32_t s_last_relay_msg_ms = 0; // escrito por onMessage() (task do ESP-NOW)
static uint32_t s_last_heartbeat_ms = 0;
static uint32_t s_last_battery_ms = 0;
static bool s_battery_sensor_present = false;

// Dados do OBD-II, preenchidos a partir de MsgType::ObdData (ver onMessage())
// enviado pela placa de reles, que fala com o adaptador ELM327 via Bluetooth
// Classico (ver README.md). A temperatura do cambio usa consulta especifica GM.
// rpm/speed/voltage/fuel_rate sao os parametros mais comuns em HUDs OBD-II
// comerciais (ver README.md); fuel_rate_lph e uma ESTIMATIVA calculada a
// partir do MAF (nao e um PID padrao - ver relay_main/main.cpp).
struct ObdData {
    bool connected = false;
    float engine_temp_c = 0.0f;
    bool engine_temp_valid = false;
    float trans_temp_c = 0.0f;
    bool trans_temp_valid = false;
    uint16_t rpm = 0;
    bool rpm_valid = false;
    uint8_t speed_kmh = 0;
    bool speed_valid = false;
    float voltage_v = 0.0f;
    bool voltage_valid = false;
    float fuel_rate_lph = 0.0f;
    bool fuel_rate_valid = false;
    uint8_t engine_load_pct = 0;
    bool engine_load_valid = false;
    uint8_t map_kpa = 0;
    bool map_valid = false;
    uint8_t fuel_level_pct = 0;
    bool fuel_level_valid = false;
};
static ObdData s_obd_data;

// Abaixo deste fluxo de combustivel (L/h) o consumo instantaneo em km/L nao
// e calculado - perto de zero (ex. corte de injecao em desaceleracao) a
// divisao daria um numero absurdamente alto sem significado pratico.
static const float kObdFuelRateMinLph = 0.05f;

// Converte o consumo estimado (L/h, calculado a partir do MAF - ver
// relay_main/main.cpp) para km/L (unidade usada no Brasil para consumo
// instantaneo), usando a velocidade atual: km/L = km/h / (L/h). Parado com
// o motor ligado (velocidade 0) resulta em 0.0 km/L (consumindo
// combustivel sem percorrer distancia) - um valor valido, nao um erro.
static bool compute_instant_fuel_economy_kml(const ObdData &d, float *kml_out)
{
    if (!d.fuel_rate_valid || !d.speed_valid || d.fuel_rate_lph < kObdFuelRateMinLph) {
        return false;
    }
    *kml_out = static_cast<float>(d.speed_kmh) / d.fuel_rate_lph;
    return true;
}

// Telemetria da placa de reles (MsgType::StatusReport) alem do estado dos
// canais (s_ui_mask): inclinacao do MPU6050 montado sobre ela e estado do
// sensor de nivel de agua sem contato (XKC-Y25-V) no reservatorio - ver
// onMessage() / update_relay_telemetry_display().
struct RelayTelemetry {
    bool tilt_valid = false;
    float roll_deg = 0.0f;
    float pitch_deg = 0.0f;
    bool water_level_valid = false;
    bool water_level_low = false;
};
static RelayTelemetry s_relay_telemetry;

// Resultado da ultima leitura/limpeza de DTCs (MsgType::DtcData), pedida
// pelos botoes da 4a tela - ver update_dtc_screen() / onMessage().
struct DtcInfo {
    bool has_data = false; // false ate a 1a resposta chegar (nunca pedimos ainda)
    bool mil_on = false;
    uint8_t count = 0;
    struct { uint16_t code; bool pending; } entries[kMaxDtcEntries];
};
static DtcInfo s_dtc_info;
static bool s_dtc_request_in_flight = false; // true entre o toque no botao e a resposta chegar

// Estado local (otimista) do botao Conectar/Desconectar da 3a tela - o que
// foi pedido por ultimo pela tela, nao necessariamente o estado real (esse
// vem de s_obd_data.connected, atualizado pela placa de reles).
static bool s_obd_requested_connect = true;

// Calibracao "carro no plano": ultima leitura bruta de inclinacao (MPU6050
// da placa de reles) e os offsets guardados que sao subtraidos dela nos
// medidores da 2a tela e no rotulo da tela principal. Os valores brutos
// mostrados na 3a tela nao sao alterados. Os offsets sao persistidos na NVS.
static bool s_tilt_raw_valid = false;
static float s_tilt_roll_raw = 0.0f, s_tilt_pitch_raw = 0.0f;
static float s_tilt_roll_offset = 0.0f, s_tilt_pitch_offset = 0.0f;
static const char *kTiltPrefsNamespace = "tilt";

// ======================= UI widgets =========================================

static lv_obj_t *s_screen_main = NULL;
static lv_obj_t *s_screen_dash = NULL;
static lv_obj_t *s_screen_obd = NULL;
static lv_obj_t *s_screen_obd_info = NULL;
static lv_obj_t *s_screen_dtc = NULL;

static lv_obj_t *s_label_conn = NULL;
static lv_obj_t *s_label_tilt = NULL;
static lv_obj_t *s_relay_buttons[kRelayChannels];

// Indicador de bateria (icone + percentual), replicado no canto superior
// direito das 4 telas - ver update_battery_display().
static lv_obj_t *s_label_battery_main = NULL;
static lv_obj_t *s_label_battery_dash = NULL;
static lv_obj_t *s_label_battery_obd = NULL;
static lv_obj_t *s_label_battery_obd_info = NULL;
static lv_obj_t *s_label_battery_dtc = NULL;

// Tela OBD-II: medidores (gauges) + rotulos de valor numerico.
static lv_obj_t *s_label_obd_status = NULL;
static lv_obj_t *s_label_roll_val = NULL, *s_label_pitch_val = NULL;
static lv_obj_t *s_car_roll = NULL, *s_car_pitch = NULL;

// 3a tela: informacoes gerais do OBD-II + botao Conectar/Desconectar.
static lv_obj_t *s_label_obd_info_status = NULL;
static lv_obj_t *s_label_obd_speed_val = NULL, *s_label_obd_rpm_val = NULL;
static lv_obj_t *s_label_obd_temp_val = NULL;
static lv_obj_t *s_label_obd_voltage_val = NULL, *s_label_obd_fuel_val = NULL;
// 2a coluna: PIDs extras confirmados suportados no veiculo de teste (ver
// tabela.md) que nao cabiam na 1a coluna sem estourar a tela.
static lv_obj_t *s_label_obd_engine_load_val = NULL, *s_label_obd_map_val = NULL;
static lv_obj_t *s_label_obd_fuel_level_val = NULL;
static lv_obj_t *s_btn_obd_connect = NULL, *s_label_obd_connect_btn = NULL;
static lv_obj_t *s_btn_tilt_zero = NULL, *s_label_tilt_zero_btn = NULL;
// Telemetria extra enviada pela placa de reles em MsgType::StatusReport:
// inclinacao do MPU6050 montado nela e estado do nivel do reservatorio
// (sensor XKC-Y25-V) - ver onMessage().
static lv_obj_t *s_label_relay_tilt_val = NULL;
static lv_obj_t *s_label_water_level_val = NULL;

// 4a tela: DTCs (codigos de falha) - status do MIL, lista rolavel de
// codigos e botoes Ler/Limpar (ver create_dtc_screen()/update_dtc_screen()).
static lv_obj_t *s_label_dtc_status = NULL;
static lv_obj_t *s_label_dtc_summary = NULL;
static lv_obj_t *s_list_dtc = NULL;
static lv_obj_t *s_btn_dtc_read = NULL, *s_btn_dtc_clear = NULL;

// Forward declaration - definida mais abaixo, junto da tela de painel.
static void update_dashboard_screen();

static void update_connection_label()
{
    if (!lvgl_port_lock(50)) {
        return;
    }
    if (s_paired) {
        char buf[48];
        snprintf(buf, sizeof(buf), "Rele: CONECTADO");
        lv_label_set_text(s_label_conn, buf);
        lv_obj_set_style_text_color(s_label_conn, lv_palette_main(LV_PALETTE_GREEN), 0);
    } else {
        lv_label_set_text(s_label_conn, "Rele: procurando...");
        lv_obj_set_style_text_color(s_label_conn, lv_palette_main(LV_PALETTE_RED), 0);
    }
    lvgl_port_unlock();
    update_dashboard_screen();
}

// Cria o rotulo do indicador de bateria no canto superior direito de uma
// tela, logo abaixo do rotulo de status ja existente nela (ver
// update_battery_display() para o conteudo/cor).
static lv_obj_t *create_battery_label(lv_obj_t *parent)
{
    lv_obj_t *lbl = lv_label_create(parent);
    lv_label_set_text(lbl, LV_SYMBOL_BATTERY_EMPTY " sem sensor");
    lv_obj_set_style_text_color(lbl, lv_palette_main(LV_PALETTE_GREY), 0);
    lv_obj_align(lbl, LV_ALIGN_TOP_RIGHT, -20, 45);
    return lbl;
}

// Atualiza o indicador de bateria nas 3 telas a partir de uma leitura do
// INA219 externo (lib/battery_ina219) ligado na LiPo do conector da placa -
// ver battery.h para o porque disso depender de um sensor externo. Se o
// sensor nunca foi detectado (battery::begin() falhou em setup()), mostra
// "sem sensor" em cinza, no mesmo espirito do fallback do IMU.
static void update_battery_display()
{
    if (!lvgl_port_lock(50)) {
        return;
    }

    char buf[24];
    lv_color_t color;

    if (!s_battery_sensor_present) {
        snprintf(buf, sizeof(buf), LV_SYMBOL_BATTERY_EMPTY " sem sensor");
        color = lv_palette_main(LV_PALETTE_GREY);
    } else {
        battery::Reading r = battery::read();
        if (!r.valid) {
            snprintf(buf, sizeof(buf), LV_SYMBOL_BATTERY_EMPTY " sem leitura");
            color = lv_palette_main(LV_PALETTE_GREY);
        } else {
            const char *icon;
            if (r.percent >= 80) {
                icon = LV_SYMBOL_BATTERY_FULL;
            } else if (r.percent >= 55) {
                icon = LV_SYMBOL_BATTERY_3;
            } else if (r.percent >= 30) {
                icon = LV_SYMBOL_BATTERY_2;
            } else if (r.percent >= 10) {
                icon = LV_SYMBOL_BATTERY_1;
            } else {
                icon = LV_SYMBOL_BATTERY_EMPTY;
            }
            snprintf(buf, sizeof(buf), "%s %u%%", icon, (unsigned)r.percent);
            if (r.percent >= 50) {
                color = lv_palette_main(LV_PALETTE_GREEN);
            } else if (r.percent >= 20) {
                color = lv_palette_main(LV_PALETTE_ORANGE);
            } else {
                color = lv_palette_main(LV_PALETTE_RED);
            }
        }
    }

    lv_label_set_text(s_label_battery_main, buf);
    lv_obj_set_style_text_color(s_label_battery_main, color, 0);
    lv_label_set_text(s_label_battery_dash, buf);
    lv_obj_set_style_text_color(s_label_battery_dash, color, 0);
    lv_label_set_text(s_label_battery_obd, buf);
    lv_obj_set_style_text_color(s_label_battery_obd, color, 0);
    lv_label_set_text(s_label_battery_obd_info, buf);
    lv_obj_set_style_text_color(s_label_battery_obd_info, color, 0);
    lv_label_set_text(s_label_battery_dtc, buf);
    lv_obj_set_style_text_color(s_label_battery_dtc, color, 0);

    lvgl_port_unlock();
}

static void update_relay_buttons()
{
    if (!lvgl_port_lock(50)) {
        return;
    }
    for (uint8_t ch = 0; ch < kRelayChannels; ch++) {
        bool on = ((s_ui_mask >> ch) & 0x01) != 0;
        if (on) {
            lv_obj_add_state(s_relay_buttons[ch], LV_STATE_CHECKED);
        } else {
            lv_obj_clear_state(s_relay_buttons[ch], LV_STATE_CHECKED);
        }
    }
    lvgl_port_unlock();
}

static void relay_button_event_cb(lv_event_t *e)
{
    lv_obj_t *btn = lv_event_get_target(e);
    uint8_t channel = (uint8_t)(intptr_t)lv_event_get_user_data(e);
    bool on = lv_obj_has_state(btn, LV_STATE_CHECKED);

    if (on) {
        s_ui_mask |= (uint8_t)(1 << channel);
    } else {
        s_ui_mask &= (uint8_t)~(1 << channel);
    }

    if (s_paired) {
        Message msg;
        msg.type = MsgType::SetRelay;
        msg.payload.set_relay.channel = channel;
        msg.payload.set_relay.state = on ? 1 : 0;
        send(s_relay_mac, msg);
    }
}

static void screen_gesture_event_cb(lv_event_t *e)
{
    lv_indev_t *indev = lv_indev_get_act();
    if (!indev) {
        return;
    }
    lv_dir_t dir = lv_indev_get_gesture_dir(indev);
    lv_obj_t *scr = lv_event_get_current_target(e);

    // Ordem das telas: principal, painel, OBD-II (medidores), OBD-II info, DTCs.
    lv_obj_t *const screens[] = {s_screen_main, s_screen_dash, s_screen_obd, s_screen_obd_info, s_screen_dtc};
    const int count = (int)(sizeof(screens) / sizeof(screens[0]));
    int idx = -1;
    for (int i = 0; i < count; i++) {
        if (screens[i] == scr) {
            idx = i;
            break;
        }
    }

    // lv_indev_wait_release() evita que o "soltar o dedo" (fim do gesto)
    // seja processado como um clique no widget que ficar embaixo do dedo na
    // tela nova (ex.: acionar um rele sem querer so por ter voltado da tela
    // OBD-II deslizando o dedo ate em cima de um botao).
    if (dir == LV_DIR_LEFT && idx >= 0 && idx + 1 < count) {
        lv_indev_wait_release(indev);
        lv_scr_load_anim(screens[idx + 1], LV_SCR_LOAD_ANIM_MOVE_LEFT, 250, 0, false);
    } else if (dir == LV_DIR_RIGHT && idx > 0) {
        lv_indev_wait_release(indev);
        lv_scr_load_anim(screens[idx - 1], LV_SCR_LOAD_ANIM_MOVE_RIGHT, 250, 0, false);
    }
}

// Fundo e escala ficam parados; a foto e a linha laranja giram juntas.
static void create_attitude_gauge(lv_obj_t *parent, int x, int y, int w, const char *title,
                                   const lv_img_dsc_t *background_img_src, const lv_img_dsc_t *car_img_src,
                                   lv_obj_t **value_label_out, lv_obj_t **car_img_out)
{
    lv_obj_t *clip = lv_obj_create(parent);
    lv_obj_set_size(clip, w, w);
    lv_obj_set_pos(clip, x, y);
    lv_obj_set_style_radius(clip, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_clip_corner(clip, true, 0);
    lv_obj_set_style_bg_color(clip, lv_color_black(), 0);
    lv_obj_set_style_border_width(clip, 0, 0);
    lv_obj_set_style_pad_all(clip, 0, 0);
    lv_obj_clear_flag(clip, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_clear_flag(clip, LV_OBJ_FLAG_CLICKABLE);

    lv_obj_t *background = lv_img_create(clip);
    lv_img_set_src(background, background_img_src);
    lv_obj_center(background);

    lv_obj_t *car = lv_img_create(clip);
    lv_img_set_src(car, car_img_src);
    lv_img_set_antialias(car, true);
    lv_obj_center(car);

    lv_obj_t *title_lbl = lv_label_create(clip);
    lv_label_set_text(title_lbl, title);
    lv_obj_set_style_text_font(title_lbl, &lv_font_montserrat_28, 0);
    lv_obj_set_style_text_color(title_lbl, lv_color_hex(0xffba00), 0);
    lv_obj_align(title_lbl, LV_ALIGN_TOP_MID, 0, 8);

    lv_obj_t *value_lbl = lv_label_create(clip);
    lv_obj_set_width(value_lbl, w - 20);
    lv_obj_set_style_text_align(value_lbl, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_font(value_lbl, &lv_font_montserrat_28, 0);
    lv_obj_set_style_text_color(value_lbl, lv_color_hex(0xffba00), 0);
    lv_label_set_text(value_lbl, "--");
    lv_obj_align(value_lbl, LV_ALIGN_BOTTOM_MID, 0, -16);

    *value_label_out = value_lbl;
    *car_img_out = car;
}

// Sem magnetometro, a rosa nao indica direcao real. Ela e uma camada
// separada do carro para permitir sua rotacao quando houver heading valido.
static void create_compass_placeholder(lv_obj_t *parent, int x, int y, int w, const char *title)
{
    lv_obj_t *clip = lv_obj_create(parent);
    lv_obj_set_size(clip, w, w);
    lv_obj_set_pos(clip, x, y);
    lv_obj_set_style_radius(clip, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_clip_corner(clip, true, 0);
    lv_obj_set_style_bg_color(clip, lv_color_black(), 0);
    lv_obj_set_style_border_width(clip, 0, 0);
    lv_obj_set_style_pad_all(clip, 0, 0);
    lv_obj_clear_flag(clip, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_clear_flag(clip, LV_OBJ_FLAG_CLICKABLE);

    lv_obj_t *background = lv_img_create(clip);
    lv_img_set_src(background, &img_tb_compass_bg);
    lv_obj_center(background);

    lv_obj_t *rose = lv_img_create(clip);
    lv_img_set_src(rose, &img_tb_compass_rose);
    lv_img_set_antialias(rose, true);
    lv_obj_center(rose);

    lv_obj_t *car = lv_img_create(clip);
    lv_img_set_src(car, &img_tb_top);
    lv_obj_center(car);

    lv_obj_t *title_lbl = lv_label_create(parent);
    lv_label_set_text(title_lbl, title);
    lv_obj_set_width(title_lbl, w);
    lv_obj_set_style_text_align(title_lbl, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_font(title_lbl, &lv_font_montserrat_20, 0);
    lv_obj_set_style_text_color(title_lbl, lv_color_hex(0xffba00), 0);
    lv_obj_set_pos(title_lbl, x, y - 25);

    lv_obj_t *value_lbl = lv_label_create(parent);
    lv_obj_set_width(value_lbl, w);
    lv_obj_set_style_text_align(value_lbl, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_set_style_text_font(value_lbl, &lv_font_montserrat_16, 0);
    lv_label_set_text(value_lbl, "sem sensor");
    lv_obj_set_style_text_color(value_lbl, lv_palette_main(LV_PALETTE_GREY), 0);
    lv_obj_set_pos(value_lbl, x, y + w + 6);
}

static void create_main_screen()
{
    s_screen_main = lv_obj_create(NULL);
    lv_obj_t *scr = s_screen_main;
    lv_obj_set_style_bg_color(scr, lv_color_hex(0x101418), 0);
    lv_obj_clear_flag(scr, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_event_cb(scr, screen_gesture_event_cb, LV_EVENT_GESTURE, NULL);

    lv_obj_t *title = lv_label_create(scr);
    lv_label_set_text(title, "Controle Remoto - Luzes Auxiliares");
    lv_obj_set_style_text_color(title, lv_color_white(), 0);
    lv_obj_align(title, LV_ALIGN_TOP_LEFT, 20, 15);

    s_label_conn = lv_label_create(scr);
    lv_label_set_text(s_label_conn, "Rele: procurando...");
    lv_obj_align(s_label_conn, LV_ALIGN_TOP_RIGHT, -20, 15);

    s_label_battery_main = create_battery_label(scr);

    static lv_style_t style_btn_off;
    lv_style_init(&style_btn_off);
    lv_style_set_bg_color(&style_btn_off, lv_palette_main(LV_PALETTE_GREY));

    static lv_style_t style_btn_on;
    lv_style_init(&style_btn_on);
    lv_style_set_bg_color(&style_btn_on, lv_palette_main(LV_PALETTE_GREEN));

    // 4 canais em grade 2x2 (reduzido de 6 - ver remote_protocol.h).
    const int cols = 2;
    const int btn_w = 360, btn_h = 150, col_gap = 40, row_gap = 20, margin = 20, top = 70;

    for (uint8_t ch = 0; ch < kRelayChannels; ch++) {
        int col = ch % cols;
        int row = ch / cols;
        int x = margin + col * (btn_w + col_gap);
        int y = top + row * (btn_h + row_gap);

        lv_obj_t *btn = lv_btn_create(scr);
        lv_obj_set_pos(btn, x, y);
        lv_obj_set_size(btn, btn_w, btn_h);
        lv_obj_add_flag(btn, LV_OBJ_FLAG_CHECKABLE);
        lv_obj_add_style(btn, &style_btn_off, 0);
        lv_obj_add_style(btn, &style_btn_on, LV_STATE_CHECKED);
        lv_obj_add_event_cb(btn, relay_button_event_cb, LV_EVENT_CLICKED, (void *)(intptr_t)ch);

        lv_obj_t *label = lv_label_create(btn);
        lv_label_set_text(label, kChannelLabels[ch]);
        lv_obj_center(label);

        s_relay_buttons[ch] = btn;
    }

    s_label_tilt = lv_label_create(scr);
    lv_label_set_text(s_label_tilt, "Inclinacao: --");
    lv_obj_align(s_label_tilt, LV_ALIGN_BOTTOM_LEFT, 20, -15);
    lv_obj_set_style_text_color(s_label_tilt, lv_color_white(), 0);

    lv_obj_t *hint = lv_label_create(scr);
    lv_label_set_text(hint, "Deslize p/ esquerda: Painel >");
    lv_obj_set_style_text_color(hint, lv_palette_main(LV_PALETTE_GREY), 0);
    lv_obj_align(hint, LV_ALIGN_BOTTOM_RIGHT, -20, -15);
}

static void create_obd_screen()
{
    s_screen_obd = lv_obj_create(NULL);
    lv_obj_t *scr = s_screen_obd;
    lv_obj_set_style_bg_color(scr, lv_color_hex(0x101418), 0);
    lv_obj_clear_flag(scr, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_event_cb(scr, screen_gesture_event_cb, LV_EVENT_GESTURE, NULL);

    lv_obj_t *title = lv_label_create(scr);
    lv_label_set_text(title, "Diagnostico OBD-II");
    lv_obj_set_style_text_color(title, lv_color_white(), 0);
    lv_obj_align(title, LV_ALIGN_TOP_LEFT, 20, 15);

    s_label_obd_status = lv_label_create(scr);
    lv_label_set_text(s_label_obd_status, "OBD: desconectado");
    lv_obj_set_style_text_color(s_label_obd_status, lv_palette_main(LV_PALETTE_RED), 0);
    lv_obj_align(s_label_obd_status, LV_ALIGN_TOP_RIGHT, -20, 15);

    s_label_battery_obd = create_battery_label(scr);

    // 3 medidores lado a lado, ocupando toda a largura da tela: inclinacao
    // lateral/frontal (dados reais, do MPU6050 da placa de reles, via
    // ESP-NOW) + bussola (placeholder sem sensor - ver
    // create_compass_placeholder()). Os antigos medidores ocultos de
    // "Temp. motor"/"Temp. cambio" foram removidos daqui (a temperatura do
    // motor continua real e visivel nas telas Painel e Info OBD-II - ver
    // dashboard_refresh_locked() e update_obd_info_screen()); sem eles, os
    // 3 mostradores restantes podem ser maiores (so o diametro do mostrador
    // "w" cresce - o tamanho da silhueta do carro vem das imagens em
    // vehicle_attitude_assets.h, independente de w). "top" comeca em 100
    // (em vez de 75) para abrir espaco vertical para o indicador de
    // bateria logo acima, que fica por cima do titulo do 3o medidor (lado
    // direito da tela).
    const int w = 220, gap = 50, margin = 20, top = 100;
    int x0 = margin;
    int x1 = margin + 1 * (w + gap);
    int x2 = margin + 2 * (w + gap);

    create_attitude_gauge(scr, x0, top, w, "Roll", &img_tb_roll_bg, &img_tb_roll,
                          &s_label_roll_val, &s_car_roll);
    create_attitude_gauge(scr, x1, top, w, "Pitch", &img_tb_pitch_bg, &img_tb_pitch,
                          &s_label_pitch_val, &s_car_pitch);

    create_compass_placeholder(scr, x2, top, w, "Bussola");

    lv_obj_t *hint = lv_label_create(scr);
    lv_label_set_text(hint, "< Deslize p/ direita: Painel");
    lv_obj_set_style_text_color(hint, lv_palette_main(LV_PALETTE_GREY), 0);
    lv_obj_align(hint, LV_ALIGN_BOTTOM_RIGHT, -20, -15);

    lv_obj_t *hint2 = lv_label_create(scr);
    lv_label_set_text(hint2, "Deslize p/ esquerda: Info/Conexao OBD >");
    lv_obj_set_style_text_color(hint2, lv_palette_main(LV_PALETTE_GREY), 0);
    lv_obj_align(hint2, LV_ALIGN_BOTTOM_LEFT, 20, -15);
}

// Envia MsgType::ObdControl para a placa de reles (unico chip com Bluetooth
// Classico de verdade - ver README.md) alternando conectar/desconectar do
// ELM327. Atualizacao de rotulo e otimista; o status real ("OBD: conectado/
// desconectado") vem de volta via MsgType::ObdData e atualiza
// s_label_obd_info_status separadamente.
static void obd_connect_button_event_cb(lv_event_t *e)
{
    (void)e;
    s_obd_requested_connect = !s_obd_requested_connect;

    if (s_paired) {
        Message msg;
        msg.type = MsgType::ObdControl;
        msg.payload.obd_control.connect = s_obd_requested_connect ? 1 : 0;
        send(s_relay_mac, msg);
    }

    lv_label_set_text(s_label_obd_connect_btn, s_obd_requested_connect ? "Desconectar" : "Conectar");
}

// Forward declaration - definida mais abaixo, junto de update_tilt_display().
static void update_tilt_display(float roll_deg, float pitch_deg);

static void tilt_zero_feedback_timer_cb(lv_timer_t *t)
{
    (void)t;
    lv_label_set_text(s_label_tilt_zero_btn, "Carro no plano");
}

// Guarda a inclinacao atual como "nivelado" (zero) - os valores brutos nao
// sao zerados, so os medidores/rotulo calibrados passam a descontar o
// offset. Roda dentro do lock do LVGL (callback de evento).
static void tilt_zero_button_event_cb(lv_event_t *e)
{
    (void)e;
    if (!s_tilt_raw_valid) {
        lv_label_set_text(s_label_tilt_zero_btn, "Sem leitura");
        lv_timer_set_repeat_count(lv_timer_create(tilt_zero_feedback_timer_cb, 1500, NULL), 1);
        return;
    }

    s_tilt_roll_offset = s_tilt_roll_raw;
    s_tilt_pitch_offset = s_tilt_pitch_raw;

    Preferences prefs;
    if (prefs.begin(kTiltPrefsNamespace, false)) {
        prefs.putFloat("roll", s_tilt_roll_offset);
        prefs.putFloat("pitch", s_tilt_pitch_offset);
        prefs.end();
    }

    update_tilt_display(s_tilt_roll_raw, s_tilt_pitch_raw);

    lv_label_set_text(s_label_tilt_zero_btn, "Salvo!");
    lv_timer_set_repeat_count(lv_timer_create(tilt_zero_feedback_timer_cb, 1500, NULL), 1);
}

// Cria uma linha "rotulo: valor" na 3a tela (OBD-II - informacoes gerais).
static lv_obj_t *create_info_row(lv_obj_t *parent, int x, int y, const char *label_text)
{
    lv_obj_t *lbl = lv_label_create(parent);
    lv_label_set_text(lbl, label_text);
    lv_obj_set_style_text_color(lbl, lv_palette_main(LV_PALETTE_GREY), 0);
    lv_obj_set_pos(lbl, x, y);

    lv_obj_t *val = lv_label_create(parent);
    lv_label_set_text(val, "sem dados");
    lv_obj_set_style_text_color(val, lv_palette_main(LV_PALETTE_GREY), 0);
    lv_obj_set_pos(val, x + 220, y);
    return val;
}

// 3a tela: parametros mais comuns em HUDs OBD-II comerciais (velocidade,
// RPM, temperatura do motor, tensao, consumo estimado - ver README.md) e o
// botao Conectar/Desconectar do adaptador ELM327.
static void create_obd_info_screen()
{
    s_screen_obd_info = lv_obj_create(NULL);
    lv_obj_t *scr = s_screen_obd_info;
    lv_obj_set_style_bg_color(scr, lv_color_hex(0x101418), 0);
    lv_obj_clear_flag(scr, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_event_cb(scr, screen_gesture_event_cb, LV_EVENT_GESTURE, NULL);

    lv_obj_t *title = lv_label_create(scr);
    lv_label_set_text(title, "OBD-II - Informacoes gerais");
    lv_obj_set_style_text_color(title, lv_color_white(), 0);
    lv_obj_align(title, LV_ALIGN_TOP_LEFT, 20, 15);

    s_label_obd_info_status = lv_label_create(scr);
    lv_label_set_text(s_label_obd_info_status, "OBD: desconectado");
    lv_obj_set_style_text_color(s_label_obd_info_status, lv_palette_main(LV_PALETTE_RED), 0);
    lv_obj_align(s_label_obd_info_status, LV_ALIGN_TOP_RIGHT, -20, 15);

    s_label_battery_obd_info = create_battery_label(scr);

    s_btn_obd_connect = lv_btn_create(scr);
    lv_obj_set_pos(s_btn_obd_connect, 20, 60);
    lv_obj_set_size(s_btn_obd_connect, 220, 70);
    lv_obj_add_event_cb(s_btn_obd_connect, obd_connect_button_event_cb, LV_EVENT_CLICKED, NULL);

    s_label_obd_connect_btn = lv_label_create(s_btn_obd_connect);
    lv_label_set_text(s_label_obd_connect_btn, s_obd_requested_connect ? "Desconectar" : "Conectar");
    lv_obj_center(s_label_obd_connect_btn);

    s_btn_tilt_zero = lv_btn_create(scr);
    lv_obj_set_pos(s_btn_tilt_zero, 260, 60);
    lv_obj_set_size(s_btn_tilt_zero, 220, 70);
    lv_obj_add_event_cb(s_btn_tilt_zero, tilt_zero_button_event_cb, LV_EVENT_CLICKED, NULL);

    s_label_tilt_zero_btn = lv_label_create(s_btn_tilt_zero);
    lv_label_set_text(s_label_tilt_zero_btn, "Carro no plano");
    lv_obj_center(s_label_tilt_zero_btn);

    const int row_x = 20, row_y0 = 170, row_gap = 55;
    s_label_obd_speed_val  = create_info_row(scr, row_x, row_y0 + row_gap * 0, "Velocidade:");
    s_label_obd_rpm_val    = create_info_row(scr, row_x, row_y0 + row_gap * 1, "RPM do motor:");
    s_label_obd_temp_val   = create_info_row(scr, row_x, row_y0 + row_gap * 2, "Temp. motor:");
    s_label_obd_voltage_val = create_info_row(scr, row_x, row_y0 + row_gap * 3, "Tensao da bateria:");
    s_label_obd_fuel_val   = create_info_row(scr, row_x, row_y0 + row_gap * 4, "Consumo instantaneo:");

    // 2a coluna: PIDs extras confirmados suportados no veiculo de teste
    // (0104/010B/012F - ver tabela.md), sem precisar de estimativa.
    const int row_x2 = 450;
    s_label_obd_engine_load_val = create_info_row(scr, row_x2, row_y0 + row_gap * 0, "Carga do motor:");
    s_label_obd_map_val         = create_info_row(scr, row_x2, row_y0 + row_gap * 1, "MAP (admissao):");
    s_label_obd_fuel_level_val  = create_info_row(scr, row_x2, row_y0 + row_gap * 2, "Nivel combustivel:");
    // Telemetria da placa de reles (MPU6050 + sensor de nivel XKC-Y25-V),
    // nao vem do OBD-II mas cabe nesta tela de "informacoes gerais".
    s_label_relay_tilt_val  = create_info_row(scr, row_x2, row_y0 + row_gap * 3, "Inclinacao (reles):");
    s_label_water_level_val = create_info_row(scr, row_x2, row_y0 + row_gap * 4, "Nivel reservatorio:");

    lv_obj_t *note = lv_label_create(scr);
    lv_label_set_text(note,
        "Consumo instantaneo (km/L) = velocidade / vazao estimada (MAF, AFR\n"
        "14.5:1, diesel 832 g/L); parado com o motor ligado mostra 0.0 km/L.");
    lv_obj_set_style_text_color(note, lv_palette_main(LV_PALETTE_GREY), 0);
    lv_obj_align(note, LV_ALIGN_BOTTOM_LEFT, 20, -35);

    lv_obj_t *hint = lv_label_create(scr);
    lv_label_set_text(hint, "< Deslize p/ direita: Temp./Inclinacao");
    lv_obj_set_style_text_color(hint, lv_palette_main(LV_PALETTE_GREY), 0);
    lv_obj_align(hint, LV_ALIGN_BOTTOM_RIGHT, -20, -15);

    lv_obj_t *hint2 = lv_label_create(scr);
    lv_label_set_text(hint2, "Deslize p/ esquerda: DTCs >");
    lv_obj_set_style_text_color(hint2, lv_palette_main(LV_PALETTE_GREY), 0);
    lv_obj_align(hint2, LV_ALIGN_BOTTOM_LEFT, 20, -15);
}

// Forward declaration - definida mais abaixo, perto de update_obd_info_screen().
static void update_dtc_screen();

// Envia MsgType::DtcControl pedindo uma leitura (action=0) dos DTCs - a
// placa de reles responde via MsgType::DtcData quando terminar (nao e
// instantaneo, ver relay_main/main.cpp). Enquanto isso, mostra "Lendo...".
static void dtc_read_button_event_cb(lv_event_t *e)
{
    (void)e;
    if (s_paired) {
        Message msg;
        msg.type = MsgType::DtcControl;
        msg.payload.dtc_control.action = 0;
        send(s_relay_mac, msg);
        s_dtc_request_in_flight = true;
        update_dtc_screen();
    }
}

// Igual ao de cima, mas pede limpeza (Modo 04, action=1) - a placa de reles
// re-le os codigos logo em seguida para confirmar, entao a resposta chega
// pela mesma MsgType::DtcData.
static void dtc_clear_button_event_cb(lv_event_t *e)
{
    (void)e;
    if (s_paired) {
        Message msg;
        msg.type = MsgType::DtcControl;
        msg.payload.dtc_control.action = 1;
        send(s_relay_mac, msg);
        s_dtc_request_in_flight = true;
        update_dtc_screen();
    }
}

// 4a tela: DTCs (codigos de falha) - status do MIL (luz de check engine) e
// lista dos codigos armazenados (Modo 03)/pendentes (Modo 07), com botoes
// para pedir uma leitura nova ou limpar os codigos (Modo 04). Leitura sob
// demanda (nao fica repetindo sozinha) - ver README.md/relay_main.
static void create_dtc_screen()
{
    s_screen_dtc = lv_obj_create(NULL);
    lv_obj_t *scr = s_screen_dtc;
    lv_obj_set_style_bg_color(scr, lv_color_hex(0x101418), 0);
    lv_obj_clear_flag(scr, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_event_cb(scr, screen_gesture_event_cb, LV_EVENT_GESTURE, NULL);

    lv_obj_t *title = lv_label_create(scr);
    lv_label_set_text(title, "DTCs - Codigos de falha");
    lv_obj_set_style_text_color(title, lv_color_white(), 0);
    lv_obj_align(title, LV_ALIGN_TOP_LEFT, 20, 15);

    s_label_dtc_status = lv_label_create(scr);
    lv_label_set_text(s_label_dtc_status, "Sem leitura ainda");
    lv_obj_set_style_text_color(s_label_dtc_status, lv_palette_main(LV_PALETTE_GREY), 0);
    lv_obj_align(s_label_dtc_status, LV_ALIGN_TOP_RIGHT, -20, 15);

    s_label_battery_dtc = create_battery_label(scr);

    s_btn_dtc_read = lv_btn_create(scr);
    lv_obj_set_pos(s_btn_dtc_read, 20, 60);
    lv_obj_set_size(s_btn_dtc_read, 200, 60);
    lv_obj_add_event_cb(s_btn_dtc_read, dtc_read_button_event_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *label_read = lv_label_create(s_btn_dtc_read);
    lv_label_set_text(label_read, "Ler DTCs");
    lv_obj_center(label_read);

    s_btn_dtc_clear = lv_btn_create(scr);
    lv_obj_set_pos(s_btn_dtc_clear, 240, 60);
    lv_obj_set_size(s_btn_dtc_clear, 200, 60);
    static lv_style_t style_btn_clear;
    lv_style_init(&style_btn_clear);
    lv_style_set_bg_color(&style_btn_clear, lv_palette_main(LV_PALETTE_RED));
    lv_obj_add_style(s_btn_dtc_clear, &style_btn_clear, 0);
    lv_obj_add_event_cb(s_btn_dtc_clear, dtc_clear_button_event_cb, LV_EVENT_CLICKED, NULL);
    lv_obj_t *label_clear = lv_label_create(s_btn_dtc_clear);
    lv_label_set_text(label_clear, "Limpar codigos");
    lv_obj_center(label_clear);

    s_label_dtc_summary = lv_label_create(scr);
    lv_label_set_text(s_label_dtc_summary, "Toque em \"Ler DTCs\" para consultar o veiculo");
    lv_obj_set_style_text_color(s_label_dtc_summary, lv_palette_main(LV_PALETTE_GREY), 0);
    lv_obj_align(s_label_dtc_summary, LV_ALIGN_TOP_LEFT, 20, 140);

    s_list_dtc = lv_list_create(scr);
    lv_obj_set_pos(s_list_dtc, 20, 175);
    lv_obj_set_size(s_list_dtc, 760, 250);
    lv_obj_set_style_bg_color(s_list_dtc, lv_color_hex(0x1b2127), LV_PART_MAIN);

    lv_obj_t *hint = lv_label_create(scr);
    lv_label_set_text(hint, "< Deslize p/ direita: OBD-II Info");
    lv_obj_set_style_text_color(hint, lv_palette_main(LV_PALETTE_GREY), 0);
    lv_obj_align(hint, LV_ALIGN_BOTTOM_RIGHT, -20, -15);
}

// ======================= Tela de painel (HUD) ===============================

static lv_obj_t *s_dash_speed_lbl = NULL, *s_dash_rpm_lbl = NULL;
static lv_obj_t *s_dash_tile_val[kDashTileCount];
static lv_obj_t *s_dash_status_lbl[4];
static lv_obj_t *s_dash_needle = NULL;
static lv_point_t s_dash_needle_pts[2];
static lv_point_t s_dash_base_pts[61];
static lv_point_t s_dash_zone_pts[4][61];
static lv_point_t s_dash_tick_pts[21][2];

static const uint32_t kDashColBlue = 0x00BFFF, kDashColGreen = 0xA8FF00;
static const uint32_t kDashColOrange = 0xFF8A00, kDashColRed = 0xFF304F;
static const uint32_t kDashColPurple = 0x8A2BE2, kDashColGrey = 0x7D8795;

static float dash_angle(float rpm)
{
    rpm = rpm < 0.0f ? 0.0f : (rpm > kDashRpmMax ? (float)kDashRpmMax : rpm);
    return (150.0f + 240.0f * rpm / kDashRpmMax) * PI / 180.0f;
}

static lv_point_t dash_ellipse_pt(float angle, float scale)
{
    lv_point_t p;
    p.x = (lv_coord_t)(kDashCx + cosf(angle) * kDashRx * scale);
    p.y = (lv_coord_t)(kDashCy + sinf(angle) * kDashRy * scale);
    return p;
}

// Elementos decorativos nao devem roubar toques nem gestos da tela.
static void dash_passive(lv_obj_t *obj)
{
    lv_obj_clear_flag(obj, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_clear_flag(obj, LV_OBJ_FLAG_SCROLLABLE);
}

static lv_obj_t *dash_create_line(lv_obj_t *parent, lv_point_t *pts, uint16_t count, int width, uint32_t color)
{
    lv_obj_t *line = lv_line_create(parent);
    lv_line_set_points(line, pts, count);
    lv_obj_set_style_line_width(line, width, 0);
    lv_obj_set_style_line_color(line, lv_color_hex(color), 0);
    lv_obj_set_style_line_rounded(line, true, 0);
    dash_passive(line);
    return line;
}

static void create_dash_tile(lv_obj_t *parent, int x, int y, const char *title, const char *unit,
                             uint32_t color, lv_obj_t **value_out)
{
    lv_obj_t *p = lv_obj_create(parent);
    lv_obj_set_size(p, kDashTileW, kDashTileH);
    lv_obj_set_pos(p, x, y);
    lv_obj_set_style_bg_color(p, lv_color_hex(0x11151D), 0);
    lv_obj_set_style_bg_grad_color(p, lv_color_hex(0x191E28), 0);
    lv_obj_set_style_bg_grad_dir(p, LV_GRAD_DIR_VER, 0);
    lv_obj_set_style_border_width(p, 1, 0);
    lv_obj_set_style_border_color(p, lv_color_hex(0x303743), 0);
    lv_obj_set_style_radius(p, 12, 0);
    lv_obj_set_style_pad_left(p, 14, 0);
    lv_obj_set_style_pad_right(p, 10, 0);
    lv_obj_set_style_pad_top(p, 7, 0);
    lv_obj_set_style_pad_bottom(p, 6, 0);
    dash_passive(p);

    lv_obj_t *t = lv_label_create(p);
    lv_label_set_text(t, title);
    lv_obj_set_style_text_font(t, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(t, lv_color_hex(color), 0);
    lv_obj_align(t, LV_ALIGN_TOP_LEFT, 0, 0);

    *value_out = lv_label_create(p);
    lv_label_set_text(*value_out, "--");
    lv_obj_set_style_text_font(*value_out, &lv_font_montserrat_28, 0);
    lv_obj_set_style_text_color(*value_out, lv_color_hex(kDashColGrey), 0);
    lv_obj_align(*value_out, LV_ALIGN_BOTTOM_LEFT, 0, 0);

    lv_obj_t *u = lv_label_create(p);
    lv_label_set_text(u, unit);
    lv_obj_set_style_text_font(u, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(u, lv_color_hex(kDashColGrey), 0);
    lv_obj_align(u, LV_ALIGN_BOTTOM_RIGHT, 0, 0);

    lv_obj_t *accent = lv_obj_create(p);
    lv_obj_set_size(accent, 5, kDashTileH - 2);
    lv_obj_align(accent, LV_ALIGN_LEFT_MID, -14, 0);
    lv_obj_set_style_bg_color(accent, lv_color_hex(color), 0);
    lv_obj_set_style_border_width(accent, 0, 0);
    lv_obj_set_style_radius(accent, 3, 0);
    dash_passive(accent);
}

// Painel estilo HUD: velocidade, conta-giros em arco e 8 mostradores
// (OBD-II + inclinacao calibrada), com barra de status embaixo.
static void create_dash_screen()
{
    s_screen_dash = lv_obj_create(NULL);
    lv_obj_t *scr = s_screen_dash;
    lv_obj_set_style_bg_color(scr, lv_color_hex(0x05060A), 0);
    lv_obj_set_style_bg_grad_color(scr, lv_color_hex(0x14121F), 0);
    lv_obj_set_style_bg_grad_dir(scr, LV_GRAD_DIR_VER, 0);
    lv_obj_clear_flag(scr, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_add_event_cb(scr, screen_gesture_event_cb, LV_EVENT_GESTURE, NULL);

    lv_obj_t *bar = lv_obj_create(scr);
    lv_obj_set_size(bar, 800, 3);
    lv_obj_set_pos(bar, 0, 0);
    lv_obj_set_style_bg_color(bar, lv_color_hex(kDashColPurple), 0);
    lv_obj_set_style_bg_grad_color(bar, lv_color_hex(kDashColBlue), 0);
    lv_obj_set_style_bg_grad_dir(bar, LV_GRAD_DIR_HOR, 0);
    lv_obj_set_style_border_width(bar, 0, 0);
    lv_obj_set_style_radius(bar, 0, 0);
    dash_passive(bar);

    lv_obj_t *title = lv_label_create(scr);
    lv_label_set_text(title, "PAINEL");
    lv_obj_set_style_text_font(title, &lv_font_montserrat_24, 0);
    lv_obj_set_style_text_color(title, lv_color_hex(0xF4F6F8), 0);
    lv_obj_set_pos(title, 20, 8);

    lv_obj_t *sub = lv_label_create(scr);
    lv_label_set_text(sub, "DADOS DO VEICULO  |  OBD-II");
    lv_obj_set_style_text_font(sub, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(sub, lv_color_hex(kDashColGrey), 0);
    lv_obj_set_pos(sub, 21, 38);

    s_label_battery_dash = create_battery_label(scr);
    lv_obj_align(s_label_battery_dash, LV_ALIGN_TOP_RIGHT, -20, 15);

    static lv_point_t header_left[] = {{0, 62}, {340, 62}, {350, 56}, {360, 48}};
    static lv_point_t header_right[] = {{440, 48}, {450, 56}, {460, 62}, {799, 62}};
    dash_create_line(scr, header_left, 4, 1, kDashColPurple);
    dash_create_line(scr, header_right, 4, 1, kDashColBlue);

    s_dash_speed_lbl = lv_label_create(scr);
    lv_label_set_text(s_dash_speed_lbl, "--");
    lv_obj_set_style_text_font(s_dash_speed_lbl, &lv_font_montserrat_48, 0);
    lv_obj_set_style_text_color(s_dash_speed_lbl, lv_color_hex(0xF4F6F8), 0);
    // Largura FIXA + texto centralizado dentro dela (em vez de deixar o
    // label se auto-ajustar ao conteudo): com largura automatica, o LVGL
    // recalcula o LV_ALIGN_TOP_MID a cada lv_label_set_text() com base na
    // largura atual do texto - como a quantidade de digitos da velocidade
    // muda a toda hora com dado real, o numero "pulava" horizontalmente a
    // cada atualizacao (bug reportado como "oscilacao" da tela, so visivel
    // com a placa de reles conectada mandando dados de verdade).
    lv_obj_set_width(s_dash_speed_lbl, 220);
    lv_obj_set_style_text_align(s_dash_speed_lbl, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_align(s_dash_speed_lbl, LV_ALIGN_TOP_MID, 0, 68);

    lv_obj_t *speed_unit = lv_label_create(scr);
    lv_label_set_text(speed_unit, "KM/H");
    lv_obj_set_style_text_font(speed_unit, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(speed_unit, lv_color_hex(kDashColPurple), 0);
    lv_obj_align(speed_unit, LV_ALIGN_TOP_MID, 0, 120);

    // Arco base + faixas coloridas (60 segmentos ao longo dos 240 graus).
    for (int i = 0; i <= 60; i++) {
        s_dash_base_pts[i] = dash_ellipse_pt((150.0f + 240.0f * i / 60.0f) * PI / 180.0f, 1.0f);
    }
    dash_create_line(scr, s_dash_base_pts, 61, 13, 0x252B35);

    const uint32_t zone_colors[4] = {kDashColBlue, kDashColGreen, kDashColOrange, kDashColRed};
    int zone_start = 0;
    for (int z = 0; z < 4; z++) {
        int zone_end = kDashRpmZoneEnd[z] * 60 / kDashRpmMax;
        int n = zone_end - zone_start + 1;
        for (int p = 0; p < n; p++) {
            s_dash_zone_pts[z][p] = s_dash_base_pts[zone_start + p];
        }
        dash_create_line(scr, s_dash_zone_pts[z], (uint16_t)n, 10, zone_colors[z]);
        zone_start = zone_end;
    }

    // Marcas a cada 250 rpm (maiores a cada 1000).
    for (int i = 0; i <= 20; i++) {
        float rpm = i * (kDashRpmMax / 20.0f);
        bool major = (i % 4) == 0;
        float a = dash_angle(rpm);
        s_dash_tick_pts[i][0] = dash_ellipse_pt(a, major ? 0.86f : 0.92f);
        s_dash_tick_pts[i][1] = dash_ellipse_pt(a, 1.0f);
        uint32_t color = rpm >= kDashRpmZoneEnd[2] ? kDashColRed
                       : rpm >= kDashRpmZoneEnd[1] ? kDashColOrange
                       : rpm >= kDashRpmZoneEnd[0] ? kDashColGreen
                                                   : kDashColBlue;
        dash_create_line(scr, s_dash_tick_pts[i], 2, major ? 4 : 2, color);
    }

    for (int k = 0; k <= kDashRpmMax / 1000; k++) {
        lv_point_t p = dash_ellipse_pt(dash_angle(k * 1000.0f), 0.72f);
        lv_obj_t *lbl = lv_label_create(scr);
        char buf[4];
        snprintf(buf, sizeof(buf), "%d", k);
        lv_label_set_text(lbl, buf);
        lv_obj_set_style_text_font(lbl, &lv_font_montserrat_20, 0);
        lv_obj_set_style_text_color(lbl, lv_color_hex(0xF4F6F8), 0);
        lv_obj_set_pos(lbl, p.x - 7, p.y - 10);
        dash_passive(lbl);
    }

    lv_obj_t *scale_txt = lv_label_create(scr);
    lv_label_set_text(scale_txt, "RPM x 1000");
    lv_obj_set_style_text_font(scale_txt, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(scale_txt, lv_color_hex(kDashColGrey), 0);
    lv_obj_align(scale_txt, LV_ALIGN_TOP_MID, 0, kDashCy - 52);
    dash_passive(scale_txt);

    s_dash_rpm_lbl = lv_label_create(scr);
    lv_label_set_text(s_dash_rpm_lbl, "--");
    lv_obj_set_style_text_font(s_dash_rpm_lbl, &lv_font_montserrat_48, 0);
    lv_obj_set_style_text_color(s_dash_rpm_lbl, lv_color_hex(0xF4F6F8), 0);
    // Mesma correcao de largura fixa + texto centralizado que s_dash_speed_lbl
    // (ver comentario la acima) - o RPM varia ainda mais rapido/com mais
    // digitos que a velocidade, entao era o que mais "oscilava".
    lv_obj_set_width(s_dash_rpm_lbl, 220);
    lv_obj_set_style_text_align(s_dash_rpm_lbl, LV_TEXT_ALIGN_CENTER, 0);
    lv_obj_align(s_dash_rpm_lbl, LV_ALIGN_TOP_MID, 0, kDashCy + 22);

    lv_obj_t *rpm_unit = lv_label_create(scr);
    lv_label_set_text(rpm_unit, "RPM");
    lv_obj_set_style_text_font(rpm_unit, &lv_font_montserrat_14, 0);
    lv_obj_set_style_text_color(rpm_unit, lv_color_hex(kDashColPurple), 0);
    lv_obj_align(rpm_unit, LV_ALIGN_TOP_MID, 0, kDashCy + 76);

    s_dash_needle_pts[0].x = kDashCx;
    s_dash_needle_pts[0].y = kDashCy;
    s_dash_needle_pts[1] = dash_ellipse_pt(dash_angle(0), 0.80f);
    s_dash_needle = dash_create_line(scr, s_dash_needle_pts, 2, 5, 0xF4F6F8);

    lv_obj_t *hub = lv_obj_create(scr);
    lv_obj_set_size(hub, 18, 18);
    lv_obj_set_pos(hub, kDashCx - 9, kDashCy - 9);
    lv_obj_set_style_radius(hub, LV_RADIUS_CIRCLE, 0);
    lv_obj_set_style_bg_color(hub, lv_color_hex(kDashColPurple), 0);
    lv_obj_set_style_border_width(hub, 3, 0);
    lv_obj_set_style_border_color(hub, lv_color_hex(0xF4F6F8), 0);
    dash_passive(hub);

    struct TileDef {
        const char *title;
        const char *unit;
        uint32_t color;
    };
    static const TileDef tiles[kDashTileCount] = {
        {"TEMP. MOTOR", "C", kDashColOrange},
        {"CARGA MOTOR", "%", kDashColBlue},
        {"MAP ADMISSAO", "kPa", kDashColGreen},
        {"CONSUMO EST.", "km/L", kDashColPurple},
        {"TEMP. CAMBIO", "C", kDashColGreen},
        {"COMBUSTIVEL", "%", kDashColOrange},
        {"ROLL (LATERAL)", "graus", kDashColBlue},
        {"PITCH (FRONTAL)", "graus", kDashColPurple},
    };
    const int left_x = 12, right_x = 800 - 12 - kDashTileW;
    for (int i = 0; i < kDashTileCount; i++) {
        int col_x = i < 4 ? left_x : right_x;
        int y = kDashTileTop + (i % 4) * (kDashTileH + kDashTileGap);
        create_dash_tile(scr, col_x, y, tiles[i].title, tiles[i].unit, tiles[i].color, &s_dash_tile_val[i]);
    }

    lv_obj_t *status_bar = lv_obj_create(scr);
    lv_obj_set_size(status_bar, 776, 34);
    lv_obj_set_pos(status_bar, 12, 436);
    lv_obj_set_style_bg_color(status_bar, lv_color_hex(0x0B0E14), 0);
    lv_obj_set_style_border_width(status_bar, 1, 0);
    lv_obj_set_style_border_color(status_bar, lv_color_hex(0x353B47), 0);
    lv_obj_set_style_radius(status_bar, 9, 0);
    lv_obj_set_style_pad_all(status_bar, 0, 0);
    dash_passive(status_bar);

    const int item_x[4] = {16, 206, 396, 586};
    const char *initial[4] = {"OBD-II OFFLINE", "RELE OFFLINE", "BATERIA --.- V", "RESERV. --"};
    for (int i = 0; i < 4; i++) {
        if (i > 0) {
            lv_obj_t *sep = lv_obj_create(status_bar);
            lv_obj_set_size(sep, 1, 18);
            lv_obj_set_pos(sep, item_x[i] - 12, 7);
            lv_obj_set_style_bg_color(sep, lv_color_hex(0x303640), 0);
            lv_obj_set_style_border_width(sep, 0, 0);
            dash_passive(sep);
        }
        s_dash_status_lbl[i] = lv_label_create(status_bar);
        lv_label_set_text(s_dash_status_lbl[i], initial[i]);
        lv_obj_set_style_text_font(s_dash_status_lbl[i], &lv_font_montserrat_14, 0);
        lv_obj_set_style_text_color(s_dash_status_lbl[i], lv_color_hex(kDashColGrey), 0);
        lv_obj_set_pos(s_dash_status_lbl[i], item_x[i], 8);
    }
}

// Atualiza todos os valores do painel a partir do estado atual (dados OBD-II,
// telemetria do rele e inclinacao calibrada). Chamar com o lock do LVGL ja
// tomado; update_dashboard_screen() cobre quem chama de fora dele.
static void dashboard_refresh_locked()
{
    if (!s_screen_dash) {
        return;
    }

    char buf[24];
    auto set_label = [](lv_obj_t *label, const char *text, lv_color_t color) {
        const char *current_text = lv_label_get_text(label);
        if (!current_text || strcmp(current_text, text) != 0) {
            lv_label_set_text(label, text);
        }
        if (lv_obj_get_style_text_color(label, LV_PART_MAIN).full != color.full) {
            lv_obj_set_style_text_color(label, color, 0);
        }
    };
    auto set_val = [&set_label](lv_obj_t *label, bool valid, const char *text) {
        set_label(label, valid ? text : "--", lv_color_hex(valid ? 0xF4F6F8 : kDashColGrey));
    };
    auto set_status = [&set_label](lv_obj_t *label, const char *text, uint32_t color) {
        set_label(label, text, lv_color_hex(color));
    };

    snprintf(buf, sizeof(buf), "%u", s_obd_data.speed_kmh);
    set_val(s_dash_speed_lbl, s_obd_data.speed_valid, buf);
    snprintf(buf, sizeof(buf), "%u", s_obd_data.rpm);
    set_val(s_dash_rpm_lbl, s_obd_data.rpm_valid, buf);

    float needle_rpm = s_obd_data.rpm_valid ? (float)s_obd_data.rpm : 0.0f;
    lv_point_t needle_point = dash_ellipse_pt(dash_angle(needle_rpm), 0.80f);
    if (s_dash_needle_pts[1].x != needle_point.x || s_dash_needle_pts[1].y != needle_point.y) {
        s_dash_needle_pts[1] = needle_point;
        lv_line_set_points(s_dash_needle, s_dash_needle_pts, 2);
    }

    snprintf(buf, sizeof(buf), "%.0f", s_obd_data.engine_temp_c);
    set_val(s_dash_tile_val[0], s_obd_data.engine_temp_valid, buf);
    snprintf(buf, sizeof(buf), "%u", s_obd_data.engine_load_pct);
    set_val(s_dash_tile_val[1], s_obd_data.engine_load_valid, buf);
    snprintf(buf, sizeof(buf), "%u", s_obd_data.map_kpa);
    set_val(s_dash_tile_val[2], s_obd_data.map_valid, buf);
    float dash_kml = 0.0f;
    bool dash_kml_valid = compute_instant_fuel_economy_kml(s_obd_data, &dash_kml);
    snprintf(buf, sizeof(buf), "%.1f", dash_kml);
    set_val(s_dash_tile_val[3], dash_kml_valid, buf);
    snprintf(buf, sizeof(buf), "%.0f", s_obd_data.trans_temp_c);
    set_val(s_dash_tile_val[4], s_obd_data.trans_temp_valid, buf);
    snprintf(buf, sizeof(buf), "%u", s_obd_data.fuel_level_pct);
    set_val(s_dash_tile_val[5], s_obd_data.fuel_level_valid, buf);

    snprintf(buf, sizeof(buf), "%.1f", s_tilt_roll_raw - s_tilt_roll_offset);
    set_val(s_dash_tile_val[6], s_tilt_raw_valid, buf);
    snprintf(buf, sizeof(buf), "%.1f", s_tilt_pitch_raw - s_tilt_pitch_offset);
    set_val(s_dash_tile_val[7], s_tilt_raw_valid, buf);

    if (s_obd_data.connected) {
        set_status(s_dash_status_lbl[0], "OBD-II ONLINE", kDashColGreen);
    } else {
        set_status(s_dash_status_lbl[0], "OBD-II OFFLINE", kDashColRed);
    }
    if (s_paired) {
        set_status(s_dash_status_lbl[1], "RELE CONECTADO", kDashColGreen);
    } else {
        set_status(s_dash_status_lbl[1], "RELE OFFLINE", kDashColRed);
    }
    if (s_obd_data.voltage_valid) {
        snprintf(buf, sizeof(buf), "BATERIA %.1f V", s_obd_data.voltage_v);
        set_status(s_dash_status_lbl[2], buf, 0xF4F6F8);
    } else {
        set_status(s_dash_status_lbl[2], "BATERIA --.- V", kDashColGrey);
    }
    if (!s_relay_telemetry.water_level_valid) {
        set_status(s_dash_status_lbl[3], "RESERV. --", kDashColGrey);
    } else if (s_relay_telemetry.water_level_low) {
        set_status(s_dash_status_lbl[3], "RESERV. BAIXO", kDashColRed);
    } else {
        set_status(s_dash_status_lbl[3], "RESERV. OK", kDashColGreen);
    }
}

static void update_dashboard_screen()
{
    if (!lvgl_port_lock(50)) {
        return;
    }
    dashboard_refresh_locked();
    lvgl_port_unlock();
}

// Atualiza o rotulo de texto (tela principal) e os medidores de inclinacao
// (tela OBD-II) a partir de uma leitura de inclinacao (MPU6050 da placa de
// reles). Chamado com o lock do LVGL ja tomado (update_relay_telemetry_display()
// ou callback de evento).
static void update_tilt_display(float roll_deg, float pitch_deg)
{
    s_tilt_raw_valid = true;
    s_tilt_roll_raw = roll_deg;
    s_tilt_pitch_raw = pitch_deg;

    float roll = roll_deg - s_tilt_roll_offset;
    float pitch = pitch_deg - s_tilt_pitch_offset;

    char buf[64];
    snprintf(buf, sizeof(buf), "Inclinacao: Roll %.1f  Pitch %.1f", roll, pitch);
    if (strcmp(lv_label_get_text(s_label_tilt), buf) != 0) {
        lv_label_set_text(s_label_tilt, buf);
    }

    float roll_clamped = roll < -kTiltRangeDeg ? -kTiltRangeDeg : (roll > kTiltRangeDeg ? kTiltRangeDeg : roll);
    float pitch_clamped = pitch < -kTiltRangeDeg ? -kTiltRangeDeg : (pitch > kTiltRangeDeg ? kTiltRangeDeg : pitch);

    int16_t roll_angle = (int16_t)(kAttitudeRollSign * roll_clamped * 10);
    int16_t pitch_angle = (int16_t)(kAttitudePitchSign * pitch_clamped * 10);
    lv_img_set_angle(s_car_roll, roll_angle);
    lv_img_set_angle(s_car_pitch, pitch_angle);

    auto set_tilt_value = [](lv_obj_t *label, float value, float caution, float danger) {
        char text[32];
        snprintf(text, sizeof(text), "%.1f\xC2\xB0", value);
        if (lv_obj_get_style_text_font(label, LV_PART_MAIN) != &lv_font_montserrat_28) {
            lv_obj_set_style_text_font(label, &lv_font_montserrat_28, 0);
        }
        if (strcmp(lv_label_get_text(label), text) != 0) {
            lv_label_set_text(label, text);
        }
        float magnitude = fabsf(value);
        lv_color_t color = lv_color_hex(magnitude > danger ? 0xf44336 :
                                        magnitude >= caution ? 0xff8000 : 0xffba00);
        if (lv_obj_get_style_text_color(label, LV_PART_MAIN).full != color.full) {
            lv_obj_set_style_text_color(label, color, 0);
        }
    };
    set_tilt_value(s_label_roll_val, roll, kTiltRollCautionDeg, kTiltRollDangerDeg);
    set_tilt_value(s_label_pitch_val, pitch, kTiltPitchCautionDeg, kTiltPitchDangerDeg);

    dashboard_refresh_locked();
}

// Atualiza o rotulo de status da conexao OBD-II (tela "Diagnostico OBD-II")
// a partir de uma mensagem MsgType::ObdData recebida do modulo de reles
// (que fala com o ELM327 via Bluetooth Classico - ver README.md). A
// temperatura do motor em si NAO tem mais mostrador nesta tela (removido -
// continua real e visivel nas telas Painel e Info OBD-II, ver
// dashboard_refresh_locked() e update_obd_info_screen()). Chamado de
// dentro de onMessage(), fora do lock do LVGL (toma o lock aqui).
static void update_obd_gauges()
{
    if (!lvgl_port_lock(50)) {
        return;
    }

    if (s_obd_data.connected) {
        lv_label_set_text(s_label_obd_status, "OBD: conectado (ELM327)");
        lv_obj_set_style_text_color(s_label_obd_status, lv_palette_main(LV_PALETTE_GREEN), 0);
    } else {
        lv_label_set_text(s_label_obd_status, "OBD: desconectado");
        lv_obj_set_style_text_color(s_label_obd_status, lv_palette_main(LV_PALETTE_RED), 0);
    }

    lvgl_port_unlock();
}

// Atualiza os rotulos de texto da 3a tela (OBD-II - informacoes gerais:
// velocidade, RPM, temperatura do motor, tensao da bateria, consumo
// estimado) a partir de uma mensagem MsgType::ObdData. Mesma convencao de
// lock de update_obd_gauges().
static void update_obd_info_screen()
{
    if (!lvgl_port_lock(50)) {
        return;
    }

    if (s_obd_data.connected) {
        lv_label_set_text(s_label_obd_info_status, "OBD: conectado (ELM327)");
        lv_obj_set_style_text_color(s_label_obd_info_status, lv_palette_main(LV_PALETTE_GREEN), 0);
    } else {
        lv_label_set_text(s_label_obd_info_status, "OBD: desconectado");
        lv_obj_set_style_text_color(s_label_obd_info_status, lv_palette_main(LV_PALETTE_RED), 0);
    }

    char buf[32];

    auto set_row = [](lv_obj_t *label, bool valid, const char *text) {
        lv_label_set_text(label, valid ? text : "sem dados");
        lv_obj_set_style_text_color(label, valid ? lv_color_white() : lv_palette_main(LV_PALETTE_GREY), 0);
    };

    if (s_obd_data.speed_valid) {
        snprintf(buf, sizeof(buf), "%u km/h", s_obd_data.speed_kmh);
    }
    set_row(s_label_obd_speed_val, s_obd_data.speed_valid, buf);

    if (s_obd_data.rpm_valid) {
        snprintf(buf, sizeof(buf), "%u rpm", s_obd_data.rpm);
    }
    set_row(s_label_obd_rpm_val, s_obd_data.rpm_valid, buf);

    if (s_obd_data.engine_temp_valid) {
        snprintf(buf, sizeof(buf), "%.0f C", s_obd_data.engine_temp_c);
    }
    set_row(s_label_obd_temp_val, s_obd_data.engine_temp_valid, buf);

    if (s_obd_data.voltage_valid) {
        snprintf(buf, sizeof(buf), "%.2f V", s_obd_data.voltage_v);
    }
    set_row(s_label_obd_voltage_val, s_obd_data.voltage_valid, buf);

    if (s_obd_data.fuel_rate_valid) {
        float kml = 0.0f;
        bool kml_valid = compute_instant_fuel_economy_kml(s_obd_data, &kml);
        if (kml_valid) {
            snprintf(buf, sizeof(buf), "%.1f km/L", kml);
        }
        set_row(s_label_obd_fuel_val, kml_valid, buf);
    } else {
        set_row(s_label_obd_fuel_val, false, buf);
    }

    if (s_obd_data.engine_load_valid) {
        snprintf(buf, sizeof(buf), "%u %%", s_obd_data.engine_load_pct);
    }
    set_row(s_label_obd_engine_load_val, s_obd_data.engine_load_valid, buf);

    if (s_obd_data.map_valid) {
        snprintf(buf, sizeof(buf), "%u kPa", s_obd_data.map_kpa);
    }
    set_row(s_label_obd_map_val, s_obd_data.map_valid, buf);

    if (s_obd_data.fuel_level_valid) {
        snprintf(buf, sizeof(buf), "%u %%", s_obd_data.fuel_level_pct);
    }
    set_row(s_label_obd_fuel_level_val, s_obd_data.fuel_level_valid, buf);

    lvgl_port_unlock();
}

// Atualiza os 2 rotulos extras (inclinacao da placa de reles + nivel do
// reservatorio) a partir de uma mensagem MsgType::StatusReport. Chamado de
// dentro de onMessage(), fora do lock do LVGL (toma o lock aqui) - mesma
// convencao de update_obd_info_screen().
static void update_relay_telemetry_display()
{
    if (!lvgl_port_lock(50)) {
        return;
    }

    char buf[32];

    if (s_relay_telemetry.tilt_valid) {
        snprintf(buf, sizeof(buf), "Roll %.1f / Pitch %.1f", s_relay_telemetry.roll_deg, s_relay_telemetry.pitch_deg);
        lv_label_set_text(s_label_relay_tilt_val, buf);
        lv_obj_set_style_text_color(s_label_relay_tilt_val, lv_color_white(), 0);

        update_tilt_display(s_relay_telemetry.roll_deg, s_relay_telemetry.pitch_deg);
    } else {
        lv_label_set_text(s_label_relay_tilt_val, s_paired ? "sem sensor" : "sem link");
        lv_obj_set_style_text_color(s_label_relay_tilt_val, lv_palette_main(LV_PALETTE_GREY), 0);

        s_tilt_raw_valid = false;
        lv_label_set_text(s_label_tilt, s_paired ? "Inclinacao: sensor nao detectado" : "Inclinacao: sem link");
        const char *status = s_paired ? "sem sensor" : "sem link";
        lv_obj_t *labels[] = {s_label_roll_val, s_label_pitch_val};
        for (lv_obj_t *label : labels) {
            if (lv_obj_get_style_text_font(label, LV_PART_MAIN) != &lv_font_montserrat_20) {
                lv_obj_set_style_text_font(label, &lv_font_montserrat_20, 0);
            }
            if (strcmp(lv_label_get_text(label), status) != 0) {
                lv_label_set_text(label, status);
            }
            lv_color_t grey = lv_palette_main(LV_PALETTE_GREY);
            if (lv_obj_get_style_text_color(label, LV_PART_MAIN).full != grey.full) {
                lv_obj_set_style_text_color(label, grey, 0);
            }
        }
    }

    if (s_relay_telemetry.water_level_valid) {
        if (s_relay_telemetry.water_level_low) {
            lv_label_set_text(s_label_water_level_val, "BAIXO");
            lv_obj_set_style_text_color(s_label_water_level_val, lv_palette_main(LV_PALETTE_RED), 0);
        } else {
            lv_label_set_text(s_label_water_level_val, "OK");
            lv_obj_set_style_text_color(s_label_water_level_val, lv_palette_main(LV_PALETTE_GREEN), 0);
        }
    } else {
        lv_label_set_text(s_label_water_level_val, "sem dados");
        lv_obj_set_style_text_color(s_label_water_level_val, lv_palette_main(LV_PALETTE_GREY), 0);
    }

    dashboard_refresh_locked();

    lvgl_port_unlock();
}

// Atualiza a 4a tela (DTCs) a partir de s_dtc_info/s_dtc_request_in_flight -
// ver dtc_read_button_event_cb()/dtc_clear_button_event_cb() (que pedem a
// operacao) e onMessage() (que recebe o resultado via MsgType::DtcData).
static void update_dtc_screen()
{
    if (!lvgl_port_lock(50)) {
        return;
    }

    if (s_dtc_request_in_flight) {
        lv_label_set_text(s_label_dtc_status, "Lendo...");
        lv_obj_set_style_text_color(s_label_dtc_status, lv_palette_main(LV_PALETTE_GREY), 0);
    } else if (!s_dtc_info.has_data) {
        lv_label_set_text(s_label_dtc_status, "Sem leitura ainda");
        lv_obj_set_style_text_color(s_label_dtc_status, lv_palette_main(LV_PALETTE_GREY), 0);
    } else if (s_dtc_info.mil_on) {
        lv_label_set_text(s_label_dtc_status, "MIL: LIGADA");
        lv_obj_set_style_text_color(s_label_dtc_status, lv_palette_main(LV_PALETTE_RED), 0);
    } else {
        lv_label_set_text(s_label_dtc_status, "MIL: desligada");
        lv_obj_set_style_text_color(s_label_dtc_status, lv_palette_main(LV_PALETTE_GREEN), 0);
    }

    char summary[64];
    if (s_dtc_info.has_data) {
        uint8_t stored = 0, pending = 0;
        for (uint8_t i = 0; i < s_dtc_info.count; i++) {
            if (s_dtc_info.entries[i].pending) {
                pending++;
            } else {
                stored++;
            }
        }
        snprintf(summary, sizeof(summary), "%u armazenado(s), %u pendente(s)", stored, pending);
    } else {
        snprintf(summary, sizeof(summary), "Toque em \"Ler DTCs\" para consultar o veiculo");
    }
    lv_label_set_text(s_label_dtc_summary, summary);

    lv_obj_clean(s_list_dtc);
    if (!s_dtc_info.has_data) {
        lv_list_add_text(s_list_dtc, "-");
    } else if (s_dtc_info.count == 0) {
        lv_obj_t *row = lv_list_add_text(s_list_dtc, "Nenhum codigo de falha encontrado.");
        lv_obj_set_style_text_color(row, lv_palette_main(LV_PALETTE_GREEN), 0);
    } else {
        for (uint8_t i = 0; i < s_dtc_info.count; i++) {
            char code_str[6];
            formatDtcCode(s_dtc_info.entries[i].code, code_str);
            char row_text[32];
            snprintf(row_text, sizeof(row_text), "%s (%s)", code_str,
                     s_dtc_info.entries[i].pending ? "pendente" : "armazenado");
            lv_obj_t *row = lv_list_add_text(s_list_dtc, row_text);
            lv_obj_set_style_text_color(row, s_dtc_info.entries[i].pending
                                                  ? lv_palette_main(LV_PALETTE_ORANGE)
                                                  : lv_palette_main(LV_PALETTE_RED), 0);
        }
    }

    lvgl_port_unlock();
}



// ======================= ESP-NOW ============================================

static void onMessage(const uint8_t mac[6], const Message &msg, int8_t rssi)
{
    (void)rssi;
    switch (msg.type) {
    case MsgType::Hello:
        // A relay module announced itself: pair with it (first one wins).
        if (!s_paired) {
            memcpy(s_relay_mac, mac, 6);
            addPeer(s_relay_mac);
            s_paired = true;
            Serial.println("[LCD] Pareado com o modulo de reles.");
            update_connection_label();

            // O ACK precisa ir por broadcast (nao criptografado), nao por
            // unicast para s_relay_mac: embora addPeer() acima ja deixe ESTE
            // lado pronto para criptografar, o modulo de reles ainda NAO
            // registrou este controlador como peer criptografado (ele so faz
            // isso ao processar o HelloAck, logo abaixo). Um ACK unicast
            // criptografado chegaria antes dessa chave existir do lado do
            // rele e seria descartado silenciosamente pela pilha ESP-NOW -
            // o LCD imprimia "Pareado" mas o rele nunca recebia comandos.
            Message ack;
            ack.type = MsgType::HelloAck;
            sendBroadcast(ack);
        } else if (macEquals(mac, s_relay_mac)) {
            // O rele JA pareado mandou Hello de novo: ele reiniciou (reset/
            // queda de energia) e perdeu o pareamento do lado dele. Sem
            // reenviar o HelloAck ele nunca volta a parear - e, pior, este
            // Hello renovava s_last_relay_msg_ms abaixo, entao a tela nunca
            // dava timeout e as duas pontas ficavam esperando uma a outra.
            Message ack;
            ack.type = MsgType::HelloAck;
            sendBroadcast(ack);
        } else {
            // Hello de OUTRO modulo enquanto ja pareado: ignora e NAO renova
            // o relogio do link com o rele atual.
            break;
        }
        s_last_relay_msg_ms = millis();
        break;

    case MsgType::StatusReport:
        if (!s_paired || !macEquals(mac, s_relay_mac)) {
            break;
        }
        s_ui_mask = msg.payload.status.relay_mask;
        s_relay_telemetry.tilt_valid = msg.payload.status.tilt_valid != 0;
        s_relay_telemetry.roll_deg = msg.payload.status.roll_deg;
        s_relay_telemetry.pitch_deg = msg.payload.status.pitch_deg;
        s_relay_telemetry.water_level_valid = msg.payload.status.water_level_valid != 0;
        s_relay_telemetry.water_level_low = msg.payload.status.water_level_low != 0;
        s_last_relay_msg_ms = millis();
        update_relay_buttons();
        update_relay_telemetry_display();
        break;

    case MsgType::ObdData:
        if (!s_paired || !macEquals(mac, s_relay_mac)) {
            break;
        }
        s_obd_data.connected = msg.payload.obd_data.connected != 0;
        s_obd_data.engine_temp_valid = msg.payload.obd_data.engine_temp_valid != 0;
        s_obd_data.engine_temp_c = msg.payload.obd_data.engine_temp_c;
        s_obd_data.trans_temp_valid = msg.payload.obd_data.trans_temp_valid != 0;
        s_obd_data.trans_temp_c = msg.payload.obd_data.trans_temp_c;
        s_obd_data.rpm_valid = msg.payload.obd_data.rpm_valid != 0;
        s_obd_data.rpm = msg.payload.obd_data.rpm;
        s_obd_data.speed_valid = msg.payload.obd_data.speed_valid != 0;
        s_obd_data.speed_kmh = msg.payload.obd_data.speed_kmh;
        s_obd_data.voltage_valid = msg.payload.obd_data.voltage_valid != 0;
        s_obd_data.voltage_v = msg.payload.obd_data.voltage_v;
        s_obd_data.fuel_rate_valid = msg.payload.obd_data.fuel_rate_valid != 0;
        s_obd_data.fuel_rate_lph = msg.payload.obd_data.fuel_rate_lph;
        s_obd_data.engine_load_valid = msg.payload.obd_data.engine_load_valid != 0;
        s_obd_data.engine_load_pct = msg.payload.obd_data.engine_load_pct;
        s_obd_data.map_valid = msg.payload.obd_data.map_valid != 0;
        s_obd_data.map_kpa = msg.payload.obd_data.map_kpa;
        s_obd_data.fuel_level_valid = msg.payload.obd_data.fuel_level_valid != 0;
        s_obd_data.fuel_level_pct = msg.payload.obd_data.fuel_level_pct;
        s_last_relay_msg_ms = millis();
        update_obd_gauges();
        update_obd_info_screen();
        update_dashboard_screen();
        break;

    case MsgType::DtcData:
        if (!s_paired || !macEquals(mac, s_relay_mac)) {
            break;
        }
        s_dtc_request_in_flight = false;
        s_dtc_info.has_data = true;
        s_dtc_info.mil_on = msg.payload.dtc_data.mil_on != 0;
        s_dtc_info.count = msg.payload.dtc_data.dtc_count;
        if (s_dtc_info.count > kMaxDtcEntries) {
            s_dtc_info.count = kMaxDtcEntries; // defensivo - nunca deveria vir maior
        }
        for (uint8_t i = 0; i < s_dtc_info.count; i++) {
            s_dtc_info.entries[i].code = msg.payload.dtc_data.dtcs[i].code;
            s_dtc_info.entries[i].pending = msg.payload.dtc_data.dtcs[i].pending != 0;
        }
        s_last_relay_msg_ms = millis();
        update_dtc_screen();
        break;

    default:
        break;
    }
}

// ======================= Arduino entry points ===============================

void setup()
{
    Serial.begin(115200);
    delay(1000);
    Serial.println("\n=== ESPRemotecontrol - Tela / Controlador ===");

    static esp_lcd_panel_handle_t panel_handle = NULL;
    panel_handle = waveshare_esp32_s3_rgb_lcd_init();
#if LCD_RGB_DIAGNOSTICS
    s_diag_panel = panel_handle;
    Serial.println("[RGB-DIAG] Coleta ate 7 minutos desde o boot. Envie Enter ao observar a falha.");
#endif
    wavesahre_rgb_lcd_bl_on();

    // touch_gt911_init() also initializes the shared I2C bus and the CH422G
    // IO expander, which the QMI8658 IMU driver below relies on. Its I2C
    // writes/delays can add up to several hundred ms, which is why the RGB
    // panel's vsync callback is registered only below, *after*
    // lvgl_port_init() - see waveshare_rgb_lcd_register_vsync_callback().
    esp_lcd_touch_handle_t tp_handle = touch_gt911_init();

    esp_err_t ret = lvgl_port_init(panel_handle, tp_handle);
    if (ret != ESP_OK) {
        Serial.printf("ERRO ao inicializar LVGL: %d\n", ret);
    }
    waveshare_rgb_lcd_register_vsync_callback(panel_handle);

    if (lvgl_port_lock(-1)) {
        create_main_screen();
        create_dash_screen();
        create_obd_screen();
        create_obd_info_screen();
        create_dtc_screen();
        lv_scr_load(s_screen_main);
        lvgl_port_unlock();
    }

    Preferences tilt_prefs;
    if (tilt_prefs.begin(kTiltPrefsNamespace, true)) {
        s_tilt_roll_offset = tilt_prefs.getFloat("roll", 0.0f);
        s_tilt_pitch_offset = tilt_prefs.getFloat("pitch", 0.0f);
        tilt_prefs.end();
    }

    // Indicador de bateria: depende de um INA219 EXTERNO ligado na LiPo via
    // o terminal I2C da placa (ver lib/battery_ina219/battery.h - o CS8501
    // onboard nao expoe a tensao da bateria para nenhum GPIO). Se o sensor
    // ainda nao foi ligado, update_battery_display() mostra "sem sensor".
    s_battery_sensor_present = battery::begin();
    if (s_battery_sensor_present) {
        Serial.println("Bateria: INA219 detectado.");
    } else {
        Serial.println("AVISO: INA219 nao detectado (sensor de bateria nao ligado ainda).");
    }
    update_battery_display();

    if (!begin(PAIRING_KEY, WIFI_CHANNEL, onMessage)) {
        Serial.println("ERRO: falha ao iniciar ESP-NOW!");
    }

    uint8_t mac[6];
    getOwnMac(mac);
    char macstr[18];
    macToStr(mac, macstr);
    Serial.printf("MAC deste modulo: %s (canal %u)\n", macstr, WIFI_CHANNEL);

    update_connection_label();
}

void loop()
{
    uint32_t now = millis();

#if LCD_RGB_DIAGNOSTICS
    static bool diag_finished = false;
    while (Serial.available()) {
        if (Serial.read() == '\n' && !diag_finished && esp_timer_get_time() < RGB_DIAGNOSTICS_LIMIT_US) {
            Serial.printf("[RGB-DIAG] MARCA t_ms=%llu\n", (unsigned long long)(esp_timer_get_time() / 1000));
        }
    }
    static uint32_t last_diag_ms = 0;
    bool diag_time_expired = esp_timer_get_time() >= RGB_DIAGNOSTICS_LIMIT_US;
    if (!diag_finished && (diag_time_expired || now - last_diag_ms >= RGB_DIAGNOSTICS_INTERVAL_MS)) {
        last_diag_ms = now;
        rgb_diagnostics_t diag;
        esp_err_t err = rgb_diagnostics_take(s_diag_panel, &diag);
        if (err != ESP_OK) {
            Serial.printf("[RGB-DIAG] Erro ao ler diagnostico: %s\n", esp_err_to_name(err));
        } else {
            Serial.printf("[RGB-DIAG] t_ms=%llu amostras=%lu eof=%lu..%lu esperado=%lu abaixo=%lu acima=%lu "
                          "ultima_divergencia_ms=%llu realinhamentos=%lu vsync_us=%lu..%lu isr_max_us=%lu\n",
                          (unsigned long long)(esp_timer_get_time() / 1000), (unsigned long)diag.samples,
                          (unsigned long)diag.eof_min, (unsigned long)diag.eof_max, (unsigned long)diag.eof_expected,
                          (unsigned long)diag.eof_below, (unsigned long)diag.eof_above,
                          (unsigned long long)(diag.last_eof_mismatch_us / 1000),
                          (unsigned long)diag.bounce_realignments, (unsigned long)diag.vsync_interval_min_us,
                          (unsigned long)diag.vsync_interval_max_us, (unsigned long)diag.vsync_handler_max_us);
        }
        if (diag_time_expired) {
            diag_finished = true;
            Serial.println("[RGB-DIAG] Coleta encerrada: limite de 7 minutos desde o boot.");
        }
    }
#endif

    if (s_paired && (now - s_last_heartbeat_ms >= HEARTBEAT_INTERVAL_MS)) {
        s_last_heartbeat_ms = now;
        Message hb;
        hb.type = MsgType::Heartbeat;
        hb.payload.heartbeat.uptime_s = now / 1000;
        send(s_relay_mac, hb);
    }

    // Diferenca COM SINAL: s_last_relay_msg_ms e escrito por onMessage()
    // (task do ESP-NOW) com um millis() possivelmente mais novo que o "now"
    // deste loop; em uint32_t isso estouraria e derrubaria o link a toa.
    if (s_paired && (int32_t)(now - s_last_relay_msg_ms) > (int32_t)LINK_TIMEOUT_MS) {
        Serial.println("[LCD] Link com o modulo de reles perdido.");
        s_paired = false;
        update_connection_label();
        s_relay_telemetry.tilt_valid = false;
        s_relay_telemetry.water_level_valid = false;
        update_relay_telemetry_display();
        // Sem o rele, tambem nao ha mais dados OBD-II frescos (ele que fala
        // com o ELM327) - evita mostrar valores desatualizados como validos.
        s_obd_data.connected = false;
        s_obd_data.engine_temp_valid = false;
        s_obd_data.trans_temp_valid = false;
        s_obd_data.rpm_valid = false;
        s_obd_data.speed_valid = false;
        s_obd_data.voltage_valid = false;
        s_obd_data.fuel_rate_valid = false;
        s_obd_data.engine_load_valid = false;
        s_obd_data.map_valid = false;
        s_obd_data.fuel_level_valid = false;
        update_obd_gauges();
        update_obd_info_screen();
        update_dashboard_screen();
        // Se um pedido de leitura/limpeza de DTC ficou esperando resposta e
        // o link caiu, nao fica "Lendo..." para sempre.
        if (s_dtc_request_in_flight) {
            s_dtc_request_in_flight = false;
            update_dtc_screen();
        }
    }

    if (s_battery_sensor_present && (now - s_last_battery_ms >= BATTERY_UPDATE_INTERVAL_MS)) {
        s_last_battery_ms = now;
        update_battery_display();
    }

    delay(10);
}
