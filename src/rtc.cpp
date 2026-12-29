// ============================================================================
// src/rtc.cpp — реализация драйвера DS3231 / DS1307 / внутреннего RTC RP2040
// Дата: 2026-12-29 | Ядро: Arduino-Pico (RP2040)
// Автор: Станислав, RU0AOG | Лицензия: AGPL-3.0
// ============================================================================

#include "rtc.h"    
#include "diagnostics.h"    
#include "beacon_state.h"    
#include "board_init.h"        // device_DS — шина/пины/адрес из DEVICES.TBL
#include "storage/flash_store.h"  // HwPassport — сохранение epoch внутреннего RTC

#include <pico/stdlib.h>    
#include <hardware/rtc.h>    
#include <pico/util/datetime.h>    
  
extern bool debug_flag;   // определён в RP2040_CW_Beacon.cpp    
static TwoWire*  s_wire = nullptr;    
static uint8_t   s_addr = RTC_I2C_ADDRESS;   // адрес из device_DS[4]    
static RtcStatus s_st   = { RTC_NONE, false, false, false };    
static uint32_t  s_last_poll_ms = 0;  
#define RTC_POLL_INTERVAL_MS  30000UL  
  
// Дефолтное время внутреннего RTC при отсутствии внешнего модуля:    
// маяк без DS3231/DS1307 стартует с этой даты — расписание работает,    
// TIME_INVALID не блокирует передачи.    
#define RTC_DEF_YEAR   2026    
#define RTC_DEF_MON    1    
#define RTC_DEF_DAY    1    
#define RTC_DEF_HOUR   0    
#define RTC_DEF_MIN    0    
#define RTC_DEF_SEC    0    
#define RTC_DEF_WDAY   4     // 01.01.2026 — четверг (1=Пн..7=Вс)   

#define RTC_DEFAULT_EPOCH     1767225600UL            // 2026-01-01 00:00:00 UTC 

// ----------------------------------------------------------------------------  
// BCD helpers  
// ----------------------------------------------------------------------------  
static uint8_t to_bcd(uint8_t v)   { return ((v / 10) << 4) | (v % 10); }  
static uint8_t from_bcd(uint8_t v) { return ((v >> 4) * 10) + (v & 0x0F); }  
  
// ----------------------------------------------------------------------------    
// Низкоуровневый I2C    
// ----------------------------------------------------------------------------    
static void rtc_bus_restart();   // forward decl — определение ниже    
  
static bool rtc_read_reg(uint8_t reg, uint8_t* val) {          
  if (beacon_i2c_busy()) return false;   // шина у Si5351 — не трогаем  
  rtc_bus_restart();   // Wire1 делят RTC и Si5351 — вернуть пины RTC        
  s_wire->beginTransmission(s_addr);      
  s_wire->write(reg);    
  if (s_wire->endTransmission() != 0) return false;    
  if (s_wire->requestFrom(s_addr, (uint8_t)1) != 1) return false;    
  *val = s_wire->read();    
  return true;    
}    
    
static bool rtc_write_reg(uint8_t reg, uint8_t val) {        
  if (beacon_i2c_busy()) return false;  
  rtc_bus_restart();      
  s_wire->beginTransmission(s_addr);      
  s_wire->write(reg);    
  s_wire->write(val);    
  return s_wire->endTransmission() == 0;    
}    
    
// Перепривязка шины на пины RTC — как I2C_DS_restart() в RP2040_beacon.  
// Wire1 делят DS3231 (GP14/15) и Si5351 (GP18/19): кто последний  
// сделал begin(), того и пины. Перед каждой транзакцией — свой restart.  
static void rtc_bus_restart() {    
  if (device_DS[0] != 1 || !s_wire) return;    
  s_wire->end();    
  i2c_bus_recovery(device_DS[2], device_DS[3]);   // SDA могла остаться прижатой слейвом  
  s_wire->setSDA(device_DS[2]);  
  s_wire->setSCL(device_DS[3]);  
  s_wire->begin();  
  s_wire->setClock(100000);  
  s_wire->setTimeout(50);
  delayMicroseconds(200);
}  
  
static bool rtc_ping() {    
  if (beacon_i2c_busy()) return false;  
  rtc_bus_restart();    
  s_wire->beginTransmission(s_addr);  
  return s_wire->endTransmission() == 0;  
}  
  
// ----------------------------------------------------------------------------  
// БЕЗОПАСНЫЙ детект DS3231 vs DS1307 (спецификация V2.3 п.1)  
//  
// У DS3231 регистр 0x0F — статус: OSF(7), зарезерв.(6..4), EN32kHz(3),  
// BSY(2), A2F(1), A1F(0). Флаги сбрасываются записью 0; запись 1 их  
// НЕ меняет. Зарезервированные биты читаются нулями.  
// У DS1307 адрес 0x0F — обычный байт SRAM: вернёт записанное.  
//  
// Пробник: 0x70 | 0x80 | 0x03 | (saved & 0x08)  
//   0x70 — шаблон в зарезервированных битах (детект);  
//   0x80 — не сбрасывать OSF;  
//   0x03 — не сбрасывать A1F/A2F;  
//   saved & 0x08 — сохранить EN32kHz.  
// ----------------------------------------------------------------------------  
static RtcType rtc_detect() {  
  uint8_t saved = 0;  
  if (!rtc_read_reg(0x0F, &saved)) return RTC_NONE;  
  
  uint8_t probe = 0x70 | 0x80 | 0x03 | (saved & 0x08);  
  if (!rtc_write_reg(0x0F, probe)) return RTC_NONE;  
  
  uint8_t r = 0;  
  if (!rtc_read_reg(0x0F, &r)) return RTC_NONE;  
  
  if ((r & 0x70) == 0x70) {  
    // DS1307: 0x0F — SRAM, шаблон сохранился.  
    // Возвращаем исходный байт пользователя — детект не портит данные.  
    rtc_write_reg(0x0F, saved);  
    return RTC_DS1307;  
  }  
  
  // DS3231: зарезервированные биты вернулись нулями.  
  // Восстанавливаем статус-регистр (запись saved безопасна:  
  // единицы в OSF/A1F/A2F не меняют их, нули — сбрасывают, но они  
  // и так не были затронуты пробником).  
  rtc_write_reg(0x0F, saved);  
  return RTC_DS3231;  
}  
  
// ----------------------------------------------------------------------------  
// Проверка статуса осциллятора и достоверности времени  
// ----------------------------------------------------------------------------  
static void rtc_check_status() {  
  if (s_st.type == RTC_DS1307) {  
    // CH — бит 7 регистра секунд (0x00): 1 = осциллятор остановлен  
    uint8_t sec = 0;  
    if (rtc_read_reg(0x00, &sec)) {  
      s_st.oscillator_status_ok = ((sec & 0x80) == 0);  
      if (sec & 0x80) {  
        // Запускаем остановленный осциллятор (как в V1)  
        rtc_write_reg(0x00, sec & 0x7F);  
        s_st.oscillator_status_ok = true;   // разрешён; факт — по времени  
      }  
    }  
  } else if (s_st.type == RTC_DS3231) {  
    // OSF — бит 7 регистра 0x0F: 1 = была остановка осциллятора  
    uint8_t st = 0;  
    if (rtc_read_reg(0x0F, &st)) {  
      s_st.oscillator_status_ok = ((st & 0x80) == 0);  
      if (st & 0x80) {  
        diag_event(EV_RTC_ERROR, 1);   // OSF был установлен — время под вопросом  
        // Флаг НЕ сбрасываем автоматически: пусть оператор видит событие.  
        // Сброс — по команде SET TIME после установки корректного времени.  
      }  
    }  
  }  
}  
  
// Правдоподобность даты: год 2024..2099, месяц 1..12, день 1..31  
static bool rtc_plausible(uint16_t y, uint8_t mo, uint8_t d) {  
  return (y >= 2024 && y <= 2099 && mo >= 1 && mo <= 12 && d >= 1 && d <= 31);  
}  
  
// ----------------------------------------------------------------------------  
// Инициализация  
// ----------------------------------------------------------------------------  
void rtc_dev_init(TwoWire* pWire) {  
  (void)pWire;
  memset(&s_st, 0, sizeof(s_st));    
    
  // Шина/пины/адрес — строго из DEVICES.TBL (device_DS).
  // Если в таблице нет DS3231/DS1307, шину не дёргаем — сразу переходим на внутренний RTC.
  if (device_DS[0] == 1) {    
    s_wire = (device_DS[1] == 0) ? &Wire : &Wire1;    
    s_addr = device_DS[4];    
    s_wire->end();
    i2c_bus_recovery(device_DS[2], device_DS[3]);
    s_wire->setSDA(device_DS[2]);    
    s_wire->setSCL(device_DS[3]);    
    s_wire->begin();    
    s_wire->setClock(100000);    
    s_wire->setTimeout(50);
    delay(2);
  } else {    
    s_wire = nullptr;    
  }    
    
  if (!s_wire || !rtc_ping()) {      
    // Внешний RTC не отвечает — резерв: внутренний RTC RP2040    
    s_st.type = RTC_INTERNAL;    
    rtc_init();                          // Pico SDK: запуск внутреннего RTC    
    s_st.responding = true;    
    s_st.oscillator_status_ok = true;    
    // Политика А: часы идут, time_valid=true, расписание не заморожено.      
    // Приоритет — сохранённый epoch из паспорта (переживает ребут),      
    // иначе дефолтная дата. Оператор ставит точное время по SET TIME.      
    const HwPassport* pp = flash_store_passport();      
    if (pp && pp->rtc_epoch_saved >= RTC_DEFAULT_EPOCH) {      
      // epoch -> datetime: грубая конверсия через days-счёт      
      uint32_t e = pp->rtc_epoch_saved;      
      uint32_t days = e / 86400UL;      
      uint32_t rem  = e % 86400UL;      
      uint16_t y = 1970;      
      while (true) {      
        uint16_t dy = 365 + ((y % 4 == 0 && (y % 100 != 0 || y % 400 == 0)) ? 1 : 0);      
        if (days < dy) break;      
        days -= dy; y++;      
      }      
      static const uint8_t md[12] = {31,28,31,30,31,30,31,31,30,31,30,31};      
      uint8_t mo = 1;      
      while (true) {      
        uint8_t dm = md[mo - 1];      
        if (mo == 2 && (y % 4 == 0 && (y % 100 != 0 || y % 400 == 0))) dm = 29;      
        if (days < dm) break;      
        days -= dm; mo++;      
      }      
      uint8_t wd = (uint8_t)(((e / 86400UL) + 4) % 7);   // 01.01.1970 = четверг      
      if (wd == 0) wd = 7;      
      rtc_set_datetime(y, mo, (uint8_t)(days + 1),      
                       (uint8_t)(rem / 3600), (uint8_t)((rem % 3600) / 60),      
                       (uint8_t)(rem % 60), wd);      
      if (debug_flag)        
        Serial.printf("[RTC] внутренний RTC: восстановлен epoch %lu\n",        
                      (unsigned long)e);        
    } else {        
      rtc_set_datetime(RTC_DEF_YEAR, RTC_DEF_MON, RTC_DEF_DAY,        
                       RTC_DEF_HOUR, RTC_DEF_MIN, RTC_DEF_SEC, RTC_DEF_WDAY);        
    }
    diag_event(EV_RTC_ERROR, 2);
    rt.rtc_responding = true;
    rt.rtc_oscillator_status_ok = true;
    rt.rtc_time_valid = s_st.time_valid;   // true, если SDK принял дату
    if (debug_flag) {
      if (pp && pp->rtc_epoch_saved >= RTC_DEFAULT_EPOCH)
        Serial.println(F("[RTC] внешний не найден — внутренний RTC, время из паспорта"));
      else
        Serial.println(F("[RTC] внешний не найден — внутренний RTC, дефолтная дата"));
    }
    return;
  }

  s_st.responding = true;
  s_st.type = rtc_detect();
  if (s_st.type == RTC_NONE) s_st.type = RTC_DS3231;  // отвечает, но детект неясен

  rtc_check_status();

  // Достоверность времени
  uint16_t y; uint8_t mo, d, h, mi, se, wd;  
  if (rtc_get_datetime(&y, &mo, &d, &h, &mi, &se, &wd)) {  
    s_st.time_valid = rtc_plausible(y, mo, d) && s_st.oscillator_status_ok;  
  }  
  
  rt.rtc_responding            = s_st.responding;  
  rt.rtc_oscillator_status_ok  = s_st.oscillator_status_ok;  
  rt.rtc_time_valid            = s_st.time_valid;  
  
  if (debug_flag) {  
    Serial.printf("[RTC] Тип=%d OSF/CH ok=%d time_valid=%d\n",  
                  s_st.type, s_st.oscillator_status_ok, s_st.time_valid);  
  }  
}  
  
// ----------------------------------------------------------------------------  
// Чтение времени  
// ----------------------------------------------------------------------------  
bool rtc_get_datetime(uint16_t* year, uint8_t* mon, uint8_t* day,  
                      uint8_t* hour, uint8_t* min, uint8_t* sec,  
                      uint8_t* wday) {  
  if (s_st.type == RTC_INTERNAL) {  
    datetime_t t;  
    if (!rtc_get_datetime(&t)) return false;   // SDK-функция  
    *year = t.year; *mon = t.month; *day = t.day;  
    *hour = t.hour; *min = t.min; *sec = t.sec;  
    *wday = (t.dotw == 0) ? 7 : t.dotw;        // SDK: 0=Вс → 1..7 Пн=1  
    return true;  
  }  
  
  if (!s_wire || !s_st.responding) return false;      
  if (beacon_i2c_busy()) return false;   // шина у Si5351  
      
  rtc_bus_restart();      
  s_wire->beginTransmission(s_addr);        
  s_wire->write(0x00);        
  if (s_wire->endTransmission() != 0) return false;    
  if (s_wire->requestFrom(s_addr, (uint8_t)7) != 7) return false;    
  
  uint8_t b[7];  
  for (uint8_t i = 0; i < 7; i++) b[i] = s_wire->read();  
  
  *sec  = from_bcd(b[0] & 0x7F);  
  *min  = from_bcd(b[1] & 0x7F);  
  *hour = from_bcd(b[2] & 0x3F);        // 24-часовой формат  
  *wday = b[3] & 0x07;                  // 1..7  
  *day  = from_bcd(b[4] & 0x3F);  
  *mon  = from_bcd(b[5] & 0x1F);  
  *year = 2000 + from_bcd(b[6]);  
  return true;  
}  
  
// ----------------------------------------------------------------------------  
// Установка времени  
// ----------------------------------------------------------------------------  
bool rtc_set_datetime(uint16_t year, uint8_t mon, uint8_t day,  
                      uint8_t hour, uint8_t min, uint8_t sec, uint8_t wday) {  
  if (s_st.type == RTC_INTERNAL) {  
    datetime_t t = { (int16_t)year, (int8_t)mon, (int8_t)day,  
                     (int8_t)((wday == 7) ? 0 : wday),  
                     (int8_t)hour, (int8_t)min, (int8_t)sec };  
    bool ok = rtc_set_datetime(&t);    // SDK  
    if (ok) { s_st.time_valid = true; rt.rtc_time_valid = true; }  
    return ok;  
  }  
  
  if (!s_wire || !s_st.responding) return false;      
  if (beacon_i2c_busy()) return false;   // шина у Si5351  
      
  rtc_bus_restart();      
  s_wire->beginTransmission(s_addr);        
  s_wire->write(0x00);        
  s_wire->write(to_bcd(sec) & 0x7F);   // CH=0 — осциллятор разрешён      
  s_wire->write(to_bcd(min));  
  s_wire->write(to_bcd(hour) & 0x3F);  // 24-часовой режим  
  s_wire->write(wday & 0x07);  
  s_wire->write(to_bcd(day));  
  s_wire->write(to_bcd(mon));  
  s_wire->write(to_bcd(year % 100));  
  if (s_wire->endTransmission() != 0) return false;  
  
  // После установки корректного времени у DS3231 сбрасываем OSF —  
  // оператор подтвердил время, флаг остановки больше не нужен.  
  if (s_st.type == RTC_DS3231) {  
    uint8_t st = 0;  
    if (rtc_read_reg(0x0F, &st) && (st & 0x80)) {  
      rtc_write_reg(0x0F, st & 0x7F);  // OSF=0, остальное не трогаем  
    }  
  }  
  
  s_st.oscillator_status_ok = true;  
  s_st.time_valid = true;  
  rt.rtc_oscillator_status_ok = true;  
  rt.rtc_time_valid = true;  
  return true;  
} 

// Сброс флага OSF (бит 7 регистра 0x0F) у DS3231 — после установки времени.  
// У DS1307 регистра статуса нет — вызов безвреден/игнорируется.  
bool rtc_clear_osf(void) {    
  if (s_st.type != RTC_DS3231 || !s_wire) return false;    
  if (beacon_i2c_busy()) return false;  
  rtc_bus_restart();    
  uint8_t st = 0;  
  if (!rtc_read_reg(0x0F, &st)) return false;  
  return rtc_write_reg(0x0F, st & 0x7F);   // сбросить OSF, сохранить EN32kHz/флаги
}  
  
// ----------------------------------------------------------------------------  
uint16_t rtc_minute_of_day() {  
  uint16_t y; uint8_t mo, d, h, mi, se, wd;  
  if (!rtc_get_datetime(&y, &mo, &d, &h, &mi, &se, &wd)) return 0xFFFF;  
  return (uint16_t)h * 60 + mi;  
}  
  
const RtcStatus* rtc_status() { return &s_st; }  
RtcType rtc_type()            { return s_st.type; }  
  
// ----------------------------------------------------------------------------  
// Периодический контроль живости RTC  
// ----------------------------------------------------------------------------  
void rtc_poll() {      
  uint32_t now = millis();      
  if ((uint32_t)(now - s_last_poll_ms) < RTC_POLL_INTERVAL_MS) return;      
  s_last_poll_ms = now;      
      
  if (s_st.type == RTC_INTERNAL) return;   // внутренний не опрашиваем  
  if (beacon_i2c_busy()) return;           // шина у Si5351 — пинг после TX    
  
  if (!rtc_ping()) {  
    if (s_st.responding) {  
      s_st.responding = false;  
      s_st.time_valid = false;  
      rt.rtc_responding = false;  
      rt.rtc_time_valid = false;           // TIME_INVALID → расписание заморожено  
      diag_event(EV_RTC_ERROR, 3);  
      diag_count_rtc_error();  
    }  
    return;  
  }  
  
  if (!s_st.responding) {    
    // RTC вернулся — повторный детект и статус    
    s_st.responding = true;    
    rt.rtc_responding = true;    
    rtc_check_status();    
    rt.rtc_oscillator_status_ok = s_st.oscillator_status_ok;    
    diag_event(EV_RECOVERY_OK, 0);    
  }    
  
  // Ревалидация времени: восстановление time_valid после потери связи    
  // или после снятия OSF (SET TIME / rtc_clear_osf).    
  if (!s_st.time_valid) {    
    uint16_t y; uint8_t mo, d, h, mi, se, wd;    
    if (rtc_get_datetime(&y, &mo, &d, &h, &mi, &se, &wd) &&    
        rtc_plausible(y, mo, d) && s_st.oscillator_status_ok) {    
      s_st.time_valid = true;    
      rt.rtc_time_valid = true;    
      diag_event(EV_RECOVERY_OK, 1);   // доверие к часам восстановлено    
    }    
  }    
}    

// ----------------------------------------------------------------------------    
// Unix time — для LogRec.epoch кольцевого лога    
// ----------------------------------------------------------------------------    
uint32_t rtc_epoch() {    
  uint16_t y; uint8_t mo, d, h, mi, se, wd;    
  if (!rtc_get_datetime(&y, &mo, &d, &h, &mi, &se, &wd)) return 0;    
  if (!rtc_plausible(y, mo, d)) return 0;    
    
  // Дни от epoch: полные годы + полные месяцы + дни    
  static const uint8_t mdays[12] = {31,28,31,30,31,30,31,31,30,31,30,31};    
  uint32_t days = 0;    
  for (uint16_t yy = 1970; yy < y; yy++)    
    days += 365 + ((yy % 4 == 0 && (yy % 100 != 0 || yy % 400 == 0)) ? 1 : 0);    
  for (uint8_t m = 1; m < mo; m++) {    
    days += mdays[m - 1];    
    if (m == 2 && (y % 4 == 0 && (y % 100 != 0 || y % 400 == 0))) days++;    
  }    
  days += d - 1;    
  return days * 86400UL + (uint32_t)h * 3600 + (uint32_t)mi * 60 + se;    
}    

// ----------------------------------------------------------------------------    
// Сохранение epoch внутреннего RTC в паспорт — вызывать ТОЛЬКО перед    
// штатным ребутом (watchdog_reboot). Внутренний RTC переживает watchdog-    
// сброс, но не переживает снятие питания — периодический сейв бессмысленен.    
// После вызова нужен flash_store_commit() ДО ребута.    
// ----------------------------------------------------------------------------    
void rtc_save_epoch() {    
  if (s_st.type != RTC_INTERNAL || !s_st.time_valid) return;    
  HwPassport p = *flash_store_passport();    
  p.rtc_epoch_saved = rtc_epoch();    
  flash_store_update_passport(&p);    
}    

// ----------------------------------------------------------------------------    
// Температура DS3231: 0x11 = целая часть (signed), 0x12 старшие 2 бита =    
// дробная (0.25°C шаг). Возврат °C×10; INT16_MIN при недоступности.    
// ----------------------------------------------------------------------------    
int16_t rtc_temperature_x10() {    
  if (s_st.type != RTC_DS3231 || !s_wire || !s_st.responding) return INT16_MIN;    
  if (beacon_i2c_busy()) return INT16_MIN;    
    
  rtc_bus_restart();    
  s_wire->beginTransmission(s_addr);    
  s_wire->write(0x11);    
  if (s_wire->endTransmission() != 0) return INT16_MIN;    
  if (s_wire->requestFrom(s_addr, (uint8_t)2) != 2) return INT16_MIN;    
    
  int8_t  hi = (int8_t)s_wire->read();          // знаковая целая часть    
  uint8_t lo = s_wire->read();                  // биты 7..6 = четверти градуса    
  // °C×10 = hi*10 + (lo>>6)*25/10 → hi*10 + (lo>>6)*2.5;    
  // точнее: четверть = 0.25°C = 2.5 ед. ×10 — округляем до целых    
  int16_t frac = (int16_t)((lo >> 6) * 25);     // 0/25/50/75 → ×0.1°C    
  return (int16_t)(hi * 10 + (frac + 5) / 10);  // округление до 0.1°C    
}    
