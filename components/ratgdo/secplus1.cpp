
#ifdef PROTOCOL_SECPLUSV1

#include "secplus1.h"
#include "ratgdo.h"

#include "common.h"
#include "esphome/core/gpio.h"
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "esphome/core/log.h"
#include "esphome/core/scheduler.h"

namespace esphome::ratgdo {
namespace secplus1 {

    using namespace scheduler_ids;
    ESPHOME_LOG_TAG(TAG, "ratgdo_secplus1");
    static constexpr uint32_t DOOR_STATE_CALLBACK_TIMEOUT = 2000;

    void Secplus1::setup(RATGDOComponent* ratgdo, Scheduler* scheduler, InternalGPIOPin* rx_pin, InternalGPIOPin* tx_pin)
    {
        this->ratgdo_ = ratgdo;
        this->scheduler_ = scheduler;
        this->tx_pin_ = tx_pin;
        this->rx_pin_ = rx_pin;

        this->uart_.begin(1200, RATGDO_UART_8E1, rx_pin->get_pin(), tx_pin->get_pin(), true);

        this->traits_.set_features(HAS_DOOR_STATUS | HAS_LIGHT_TOGGLE | HAS_LOCK_TOGGLE);
    }

    void Secplus1::loop()
    {
        auto rx_cmd = this->read_command();
        if (rx_cmd) {
            this->handle_command(rx_cmd.value());
        }
        if (this->flags_.inject_0x38_pending) {
            // The opener answers the panel's 0x37 with one byte ~20 ms later, and the panel's
            // next traffic starts ~240 ms after the 0x37. Sending 0x38 straight after the 0x37
            // collides with that answer, so wait for it (or 50 ms if none comes), let the line
            // settle for 5 ms, and send in the gap. Give up if the gap is too old to be safe.
            const uint32_t now = millis();
            const uint32_t since_poll = now - this->last_0x37_;
            if (since_poll > 150) {
                ESP_LOGW(TAG, "[%d] Missed the 0x38 window after a 0x37 poll (%u ms)", now, since_poll);
                this->flags_.inject_0x38_pending = false;
            } else if ((this->flags_.got_0x37_reply && now - this->last_rx_ >= 5) || since_poll >= 50) {
                this->flags_.inject_0x38_pending = false;
                // Sent without transmit_byte()'s log line: logging over the API inside the
                // ~25 ms in which the reply arrives looked like it garbled the reply on ESP8266.
                this->uart_.write(static_cast<uint8_t>(CommandType::QUERY_DOOR_STATUS));
                this->last_tx_ = millis();
                this->sent_0x38_ = this->last_tx_;
                this->last_status_query_ = this->sent_0x38_;
                this->flags_.awaiting_0x38_resp = true;
            }
        }
        auto tx_cmd = this->pending_tx();
        if (
            (millis() - this->last_tx_) > 200 && // don't send twice in a period
            (millis() - this->last_rx_) > 50 && // time to send it
            tx_cmd && // have pending command
            !(this->flags_.is_0x37_panel && tx_cmd.value() == CommandType::TOGGLE_LOCK_PRESS) && this->wall_panel_emulation_state_ != WallPanelEmulationState::RUNNING) {
            this->do_transmit_if_pending();
        }
    }

    void Secplus1::dump_config()
    {
        ESP_LOGCONFIG(TAG, "  Protocol: SEC+ v1");
    }

    void Secplus1::on_shutdown()
    {
        this->uart_.on_shutdown();
    }

    void Secplus1::sync()
    {
        this->wall_panel_emulation_state_ = WallPanelEmulationState::WAITING;
        this->wall_panel_emulation_start_ = millis();
        this->flags_.wall_panel_starting = false;
        this->door_state = DoorState::UNKNOWN;
        this->light_state = LightState::UNKNOWN;
        this->scheduler_->cancel_timeout(this->ratgdo_, TIMEOUT_WALL_PANEL_EMULATION);
        this->wall_panel_emulation();

        this->ratgdo_->set_timeout(45000, [this] {
            if (this->door_state == DoorState::UNKNOWN) {
                ESP_LOGW(TAG, "Triggering sync failed actions.");
                this->ratgdo_->sync_failed = true;
            }
        });
    }

    void Secplus1::wall_panel_emulation(size_t index)
    {
        if (this->flags_.wall_panel_starting) {
            this->wall_panel_emulation_state_ = WallPanelEmulationState::WAITING;
        } else if (this->wall_panel_emulation_state_ == WallPanelEmulationState::WAITING) {
            ESP_LOGD(TAG, "Looking for security+ 1.0 wall panel...");

            if (this->door_state != DoorState::UNKNOWN || this->light_state != LightState::UNKNOWN) {
                ESP_LOG1(TAG, "Wall panel detected");
                return;
            }
            if (millis() - this->wall_panel_emulation_start_ > 35000 && !this->flags_.wall_panel_starting) {
                ESP_LOGD(TAG, "No wall panel detected. Switching to emulation mode.");
                this->wall_panel_emulation_state_ = WallPanelEmulationState::RUNNING;
            }
            this->scheduler_->set_timeout(this->ratgdo_, TIMEOUT_WALL_PANEL_EMULATION, 2000, [this] {
                this->wall_panel_emulation();
            });
            return;
        } else if (this->wall_panel_emulation_state_ == WallPanelEmulationState::RUNNING) {
#ifdef USE_ESP8266
            // ESP_LOG2(TAG, "[Wall panel emulation] Sending byte: [%02X]", progmem_read_byte(&secplus1_states[index]));
#else
            // ESP_LOG2(TAG, "[Wall panel emulation] Sending byte: [%02X]", secplus1_states[index]);
#endif

            if (index < 15 || !this->do_transmit_if_pending()) {
#ifdef USE_ESP8266
                this->transmit_byte(progmem_read_byte(&secplus1_states[index]));
#else
                this->transmit_byte(secplus1_states[index]);
#endif
                // gdo response simulation for testing
#ifdef USE_ESP8266
                // auto resp = progmem_read_byte(&secplus1_states[index]) == 0x39 ? 0x00 :
                //             progmem_read_byte(&secplus1_states[index]) == 0x3A ? 0x5C :
                //             progmem_read_byte(&secplus1_states[index]) == 0x38 ? 0x52 : 0xFF;
#else
                // auto resp = secplus1_states[index] == 0x39 ? 0x00 :
                //             secplus1_states[index] == 0x3A ? 0x5C :
                //             secplus1_states[index] == 0x38 ? 0x52 : 0xFF;
#endif
                // if (resp != 0xFF) {
                //     this->transmit_byte(resp, true);
                // }

                index += 1;
                if (index == 18) {
                    index = 15;
                }
            }
            this->scheduler_->set_timeout(this->ratgdo_, TIMEOUT_WALL_PANEL_EMULATION, 250, [this, index] {
                this->wall_panel_emulation(index);
            });
        }
    }

    void Secplus1::light_action(LightAction action)
    {
        ESP_LOG1(TAG, "Light action: %s", LOG_STR_ARG(LightAction_to_string(action)));
        if (action == LightAction::UNKNOWN) {
            return;
        }
        if (
            action == LightAction::TOGGLE || (action == LightAction::ON && this->light_state == LightState::OFF) || (action == LightAction::OFF && this->light_state == LightState::ON)) {
            this->toggle_light();
        }
    }

    void Secplus1::lock_action(LockAction action)
    {
        ESP_LOG1(TAG, "Lock action: %s", LOG_STR_ARG(LockAction_to_string(action)));
        if (action == LockAction::UNKNOWN) {
            return;
        }
        if (
            action == LockAction::TOGGLE || (action == LockAction::LOCK && this->lock_state == LockState::UNLOCKED) || (action == LockAction::UNLOCK && this->lock_state == LockState::LOCKED)) {
            this->toggle_lock();
        }
    }

    void Secplus1::set_door_state_expiry()
    {
        this->scheduler_->set_timeout(this->ratgdo_, TIMEOUT_DOOR_STATE_EXPIRY, DOOR_STATE_CALLBACK_TIMEOUT, [this]() {
            ESP_LOGW(TAG, "Door state callback expired, clearing");
            this->on_door_state_.clear();
        });
    }

    void Secplus1::cancel_door_state_expiry()
    {
        this->scheduler_->cancel_timeout(this->ratgdo_, TIMEOUT_DOOR_STATE_EXPIRY);
    }

    void Secplus1::door_action(DoorAction action)
    {
        ESP_LOG1(TAG, "Door action: %s, door state: %s", LOG_STR_ARG(DoorAction_to_string(action)), LOG_STR_ARG(DoorState_to_string(this->door_state)));
        if (action == DoorAction::UNKNOWN) {
            return;
        }

        const uint32_t double_toggle_delay = 1000;
        if (action == DoorAction::TOGGLE) {
            this->toggle_door();
        } else if (action == DoorAction::OPEN) {
            if (this->door_state == DoorState::CLOSED || this->door_state == DoorState::CLOSING) {
                this->toggle_door();
            } else if (this->door_state == DoorState::STOPPED) {
                this->toggle_door(); // this starts closing door
                // When the outer callback fires and registers an inner callback,
                // on_door_state() replaces the outer's expiry with a new one for
                // the inner callback (same timeout ID = replace, not add).
                this->on_door_state([this](DoorState s) {
                    if (s == DoorState::CLOSING) {
                        // this changes direction of the door on some openers, on others it stops it
                        this->toggle_door();
                        this->on_door_state([this](DoorState s) {
                            if (s == DoorState::STOPPED) {
                                this->toggle_door();
                            }
                        });
                    }
                });
            }
        } else if (action == DoorAction::CLOSE) {
            if (this->door_state == DoorState::OPEN) {
                this->toggle_door();
            } else if (this->door_state == DoorState::OPENING) {
                this->toggle_door(); // this switches to stopped
                // another toggle needed to close
                this->on_door_state([this](DoorState s) {
                    if (s == DoorState::STOPPED) {
                        this->toggle_door();
                    }
                });
            } else if (this->door_state == DoorState::STOPPED) {
                this->toggle_door();
            }
        } else if (action == DoorAction::STOP) {
            if (this->door_state == DoorState::OPENING) {
                this->toggle_door();
            } else if (this->door_state == DoorState::CLOSING) {
                this->toggle_door(); // this switches to opening

                // another toggle needed to stop
                this->on_door_state([this](DoorState s) {
                    if (s == DoorState::OPENING) {
                        this->toggle_door();
                    }
                });
            }
        }
    }

    void Secplus1::toggle_light()
    {
        this->enqueue_transmit(CommandType::TOGGLE_LIGHT_PRESS);
    }

    void Secplus1::toggle_lock()
    {
        this->enqueue_transmit(CommandType::TOGGLE_LOCK_PRESS);
    }

    void Secplus1::toggle_door()
    {
        this->enqueue_transmit(CommandType::TOGGLE_DOOR_PRESS);
        if (!this->flags_.is_0x37_panel) {
            this->enqueue_transmit(CommandType::QUERY_DOOR_STATUS, millis() + 600);
        }
        if (this->door_state == DoorState::STOPPED || this->door_state == DoorState::OPEN || this->door_state == DoorState::CLOSED) {
            this->flags_.door_moving = true;
            this->door_moving_since_ = millis();
        }
    }

    Result Secplus1::call(Args args)
    {
        return { };
    }

    optional<RxCommand> Secplus1::read_command()
    {
        if (!this->flags_.rx_reading_msg) {
            while (this->uart_.available()) {
                uint8_t ser_byte = this->uart_.read();
                this->last_rx_ = millis();
                const bool is_command_byte = ser_byte >= 0x30 && ser_byte <= 0x3A;

                if (this->flags_.awaiting_0x38_resp) {
                    const uint32_t since_tx = this->last_rx_ - this->sent_0x38_;
                    if (since_tx < 3 || (ser_byte == 0x38 && since_tx <= 60)) {
                        // our own 0x38 echoing back, possibly garbled by the half-duplex line.
                        // Checked first: a garbled echo can land in the command range.
                        continue; // own echo; deliberately not logged (reply window)
                    } else if (since_tx > 60 || is_command_byte) {
                        // no answer to our 0x38, or the panel has started talking again
                        ESP_LOGD(TAG, "[%d] No reply to 0x38 (next byte %02X after %u ms)", this->last_rx_, ser_byte, since_tx);
                        this->flags_.awaiting_0x38_resp = false;
                        // a mangled reply is only confirmed by the very next answer, never by one
                        // minutes later across silence (2026-11-27: stray 04s made phantom CLOSING)
                        this->last_short_reply_ = 0xFF;
                        if (this->no_reply_count_ < 255) {
                            this->no_reply_count_++;
                        }
                        this->infer_door_state_from_silence();
                    } else {
                        this->flags_.awaiting_0x38_resp = false;
                        ESP_LOGD(TAG, "[%d] 0x38 reply: [%02X] after %u ms", this->last_rx_, ser_byte, since_tx);
                        this->rx_byte_count_ = 0;
                        return RxCommand { CommandType::QUERY_DOOR_STATUS, ser_byte };
                    }
                }

                if (this->flags_.inject_0x38_pending && !is_command_byte && !this->flags_.got_0x37_reply && this->last_rx_ - this->last_0x37_ < 60) {
                    ESP_LOG2(TAG, "[%d] Opener answered 0x37: [%02X]", this->last_rx_, ser_byte);
                    this->flags_.got_0x37_reply = true;
                    this->rx_byte_count_ = 0;
                    continue;
                }

                if (ser_byte < 0x30 || ser_byte > 0x3A) {
                    char hex[format_hex_pretty_size(1)];
                    ESP_LOG2(TAG, "[%d] Ignoring byte [%s], baud: %d", millis(), format_hex_pretty_to(hex, &ser_byte, 1), this->uart_.baudRate());
                    this->rx_byte_count_ = 0;
                    if (this->prev_ignored_byte_ == 0x40 && (ser_byte == 0x00 || ser_byte == 0x80)) {
                        const bool running = ser_byte == 0x80;
                        if (running) {
                            this->motor_ran_since_state_ = true;
                        }
                        if (running != static_cast<bool>(this->flags_.motor_running)) {
                            this->flags_.motor_running = running;
                            this->motor_changed_at_ = this->last_rx_;
                            ESP_LOGD(TAG, "Motor %s (bus 40 %02X)", running ? "running" : "stopped", ser_byte);
                        }
                        if (running && !this->flags_.door_moving) {
                            // a remote or the panel started the door: poll every cycle while it moves
                            this->flags_.door_moving = true;
                            this->door_moving_since_ = this->last_rx_;
                        }
                    }
                    this->prev_ignored_byte_ = ser_byte;
                    continue;
                }
                this->rx_packet_[this->rx_byte_count_++] = ser_byte;
                {
                    char hex[format_hex_pretty_size(1)];
                    ESP_LOG2(TAG, "[%d] Received byte: [%s]", millis(), format_hex_pretty_to(hex, &ser_byte, 1));
                }
                this->flags_.rx_reading_msg = true;

                if (ser_byte == 0x37 || (ser_byte >= 0x30 && ser_byte <= 0x35)) {
                    this->rx_packet_[this->rx_byte_count_++] = 0;
                    this->flags_.rx_reading_msg = false;
                    this->rx_byte_count_ = 0;
                    {
                        char hex[format_hex_pretty_size(1)];
                        ESP_LOG2(TAG, "[%d] Received command: [%s]", millis(), format_hex_pretty_to(hex, &this->rx_packet_[0], 1));
                    }
                    return this->decode_packet(this->rx_packet_);
                }

                break;
            }
        }
        if (this->flags_.rx_reading_msg) {
            while (this->uart_.available()) {
                uint8_t ser_byte = this->uart_.read();
                this->last_rx_ = millis();
                {
                    char hex[format_hex_pretty_size(1)];
                    ESP_LOG2(TAG, "[%d] Received byte: [%s]", millis(), format_hex_pretty_to(hex, &ser_byte, 1));
                }

                if (ser_byte >= 0x30 && ser_byte <= 0x3A) {
                    {
                        char hex[format_hex_pretty_size(1)];
                        ESP_LOG1(TAG, "[%d] Discard incomplete packet: [%s ...]", millis(), format_hex_pretty_to(hex, &this->rx_packet_[0], 1));
                    }
                    this->rx_packet_[0] = ser_byte;
                    this->rx_byte_count_ = 1;
                    if (ser_byte == 0x37 || (ser_byte >= 0x30 && ser_byte <= 0x35)) {
                        this->rx_packet_[this->rx_byte_count_++] = 0;
                        this->flags_.rx_reading_msg = false;
                        this->rx_byte_count_ = 0;
                        {
                            char hex[format_hex_pretty_size(1)];
                            ESP_LOG2(TAG, "[%d] Received command: [%s]", millis(), format_hex_pretty_to(hex, &this->rx_packet_[0], 1));
                        }
                        return this->decode_packet(this->rx_packet_);
                    }
                    continue;
                }

                this->rx_packet_[this->rx_byte_count_++] = ser_byte;

                if (this->rx_byte_count_ == RX_LENGTH) {
                    this->flags_.rx_reading_msg = false;
                    this->rx_byte_count_ = 0;
                    this->print_rx_packet(this->rx_packet_);
                    return this->decode_packet(this->rx_packet_);
                }
            }

            if (millis() - this->last_rx_ > 100) {
                // if we have a partial packet and it's been over 100ms since last byte was read,
                // the rest is not coming (a full packet should be received in ~20ms),
                // discard it so we can read the following packet correctly
                {
                    char hex[format_hex_pretty_size(1)];
                    ESP_LOGW(TAG, "[%d] Discard incomplete packet: [%s ...]", millis(), format_hex_pretty_to(hex, &this->rx_packet_[0], 1));
                }
                this->flags_.rx_reading_msg = false;
                this->rx_byte_count_ = 0;
            }
        }

        return { };
    }

    void Secplus1::print_rx_packet(const RxPacket& packet) const
    {
        constexpr size_t hex_size = format_hex_pretty_size(RX_LENGTH);
        char hex[hex_size];
        ESP_LOG2(TAG, "[%d] Received packet: [%s]", millis(), format_hex_pretty_to(hex, packet, RX_LENGTH));
    }

    void Secplus1::print_tx_packet(const TxPacket& packet) const
    {
        constexpr size_t hex_size = format_hex_pretty_size(TX_LENGTH);
        char hex[hex_size];
        ESP_LOG2(TAG, "[%d] Sending packet: [%s]", millis(), format_hex_pretty_to(hex, packet, TX_LENGTH));
    }

    optional<RxCommand> Secplus1::decode_packet(const RxPacket& packet) const
    {
        CommandType cmd_type = to_CommandType(packet[0], CommandType::UNKNOWN);
        return RxCommand { cmd_type, packet[1] };
    }

    // unknown meaning of observed command-responses:
    // 40 00 and 40 80
    // 53 01
    // C0 3F
    // F8 3F
    // FE 3F

    void Secplus1::handle_command(const RxCommand& cmd)
    {
        if (cmd.req == CommandType::TOGGLE_DOOR_RELEASE || cmd.resp == 0x31) {
            if (this->wall_panel_emulation_state_ == WallPanelEmulationState::WAITING && this->door_state == DoorState::UNKNOWN && this->light_state == LightState::UNKNOWN) {
                ESP_LOGD(TAG, "wall panel is starting");
                this->flags_.wall_panel_starting = true;
            }
            if (cmd.req == CommandType::TOGGLE_DOOR_RELEASE) {
                this->ratgdo_->received(ButtonState::RELEASED);
            }
            return;
        } else if (cmd.req == CommandType::QUERY_DOOR_STATUS) {
            uint8_t resp = cmd.resp;
            if (this->flags_.is_0x37_panel) {
                // Local fix. On this ESP8266 with a 0x37 panel the opener's replies arrive in
                // consistent mangled forms (2026-11-26 captures): 12 for 52 open, 04 for 54 closing,
                // 06 for 56 stopped, 2A for 55 closed. Opening and closed at rest mostly get no
                // reply at all; see infer_door_state_from_silence(). A clean 51 has never been seen
                // here; upstream (#704) reads it as closed at rest, and so does this. Anything off this table is
                // ignored, and a mangled form needs a matching second reply, straight after it,
                // before it counts. Only an accepted reply resets the silence count: noise must not
                // keep a stale state alive (2026-11-27: a phantom CLOSING lasted 21 min that way).
                uint8_t norm;
                switch (resp) {
                case 0x52:
                case 0x12:
                    norm = 0x52;
                    break;
                case 0x54:
                case 0x04:
                    norm = 0x54;
                    break;
                case 0x56:
                case 0x06:
                    norm = 0x56;
                    break;
                case 0x55:
                case 0x2A:
                    norm = 0x55;
                    break;
                case 0x51:
                    norm = 0x51;
                    break;
                default:
                    ESP_LOGW(TAG, "Ignoring unexpected 0x38 reply: %02X", resp);
                    this->last_short_reply_ = 0xFF;
                    return;
                }
                if (resp != norm) {
                    if (resp != this->last_short_reply_) {
                        ESP_LOGD(TAG, "0x38 reply %02X (= %02X); waiting for a second one to confirm", resp, norm);
                        this->last_short_reply_ = resp;
                        return;
                    }
                    ESP_LOGD(TAG, "0x38 reply %02X (= %02X) confirmed", resp, norm);
                }
                this->no_reply_count_ = 0;
                // A closed door cannot start closing: it has to open first, and the motor has to
                // run. So from CLOSED, a closing reply without the motor having run is noise.
                if (norm == 0x54 && this->door_state == DoorState::CLOSED && !this->flags_.motor_running && !this->motor_ran_since_state_) {
                    ESP_LOGW(TAG, "Ignoring CLOSING reply %02X: door is closed and the motor has not run", cmd.resp);
                    this->last_short_reply_ = 0xFF;
                    return;
                }
                resp = norm;
            }
            this->last_short_reply_ = 0xFF;
            DoorState door_state;
            auto val = resp & 0x7;
            // 000 0x0 stopped
            // 001 0x1 opening (or closed at rest when bit 4 is set, e.g. 0x51 / 0xB1)
            // 010 0x2 open
            // 100 0x4 closing
            // 101 0x5 closed
            // 110 0x6 stopped

            if (val == 0x2) {
                door_state = DoorState::OPEN;
            } else if (val == 0x5) {
                door_state = DoorState::CLOSED;
            } else if (val == 0x0 || val == 0x6) {
                door_state = DoorState::STOPPED;
            } else if (val == 0x1) {
                door_state = (cmd.resp & 0x10) ? DoorState::CLOSED : DoorState::OPENING;
            } else if (val == 0x4) {
                door_state = DoorState::CLOSING;
            } else {
                door_state = DoorState::UNKNOWN;
            }

            if ((cmd.resp >= 0x30 && cmd.resp <= 0x3A) || door_state == DoorState::UNKNOWN) {
                ESP_LOG1(TAG, "Ignoring invalid door status response: %02X", cmd.resp);
                return;
            }

            if (this->maybe_door_state != door_state) {
                this->on_door_state_.trigger(door_state);
            }

            if (!this->flags_.is_0x37_panel && door_state != this->maybe_door_state) {
                this->maybe_door_state = door_state;
                ESP_LOG1(TAG, "Door maybe %s, waiting for 2nd status message to confirm", LOG_STR_ARG(DoorState_to_string(door_state)));
            } else {
                this->maybe_door_state = door_state;
                this->door_state = door_state;
                this->motor_ran_since_state_ = false;
                if (this->door_state == DoorState::STOPPED || this->door_state == DoorState::OPEN || this->door_state == DoorState::CLOSED) {
                    this->flags_.door_moving = false;
                } else if (!this->flags_.is_0x37_panel && (this->door_state == DoorState::OPENING || this->door_state == DoorState::CLOSING)) {
                    // 0x37 panels (local fix): door_moving is driven by button presses and the
                    // bus's 40 80 motor flag, which also stamp door_moving_since_ for the 60 s
                    // timeout. Setting it here from a (possibly stray) 04 reply would restart
                    // fast polling with a stale timestamp, the phantom-CLOSING pattern of 2026-11-27.
                    this->flags_.door_moving = true;
                }
                this->ratgdo_->received(door_state);
            }
        } else if (cmd.req == CommandType::QUERY_DOOR_STATUS_0x37) {
            this->flags_.is_0x37_panel = true;
            auto cmd = this->pending_tx();
            if (cmd && cmd.value() == CommandType::TOGGLE_LOCK_PRESS) {
                this->do_transmit_if_pending();
            } else {
                // inject door status request, in the gap after the opener's answer (see loop())
                if (this->flags_.door_moving && millis() - this->door_moving_since_ > 60000) {
                    ESP_LOGD(TAG, "Door still 'moving' after 60 s with no stop status; back to 10 s polls");
                    this->flags_.door_moving = false;
                }
                // A CLOSING door whose motor has been stopped for 30 s has finished: a door that
                // stopped part-way answers 06 (stopped) to every query, so with no such answer it
                // is closed. Catches a CLOSING that silence inference cannot clear because the
                // opener keeps sending noise instead of nothing.
                if (this->door_state == DoorState::CLOSING && !this->flags_.motor_running && millis() - this->motor_changed_at_ > 30000 && millis() - this->door_moving_since_ > 60000) {
                    ESP_LOGW(TAG, "CLOSING for over 60 s with the motor stopped for 30 s; inferring CLOSED");
                    this->apply_door_state(DoorState::CLOSED);
                }
                if (this->flags_.door_moving || (millis() - this->last_status_query_ > 10000)) {
                    this->last_0x37_ = millis();
                    this->flags_.got_0x37_reply = false;
                    this->flags_.inject_0x38_pending = true;
                }
            }
        } else if (cmd.req == CommandType::QUERY_OTHER_STATUS) {
            LightState light_state = to_LightState((cmd.resp >> 2) & 1, LightState::UNKNOWN);

            if (!this->flags_.is_0x37_panel && light_state != this->maybe_light_state) {
                this->maybe_light_state = light_state;
            } else {
                this->light_state = light_state;
                this->ratgdo_->received(light_state);
            }

            LockState lock_state = to_LockState((~cmd.resp >> 3) & 1, LockState::UNKNOWN);
            if (!this->flags_.is_0x37_panel && lock_state != this->maybe_lock_state) {
                this->maybe_lock_state = lock_state;
            } else {
                this->lock_state = lock_state;
                this->ratgdo_->received(lock_state);
            }
        } else if (cmd.req == CommandType::OBSTRUCTION) {
            ObstructionState obstruction_state = cmd.resp == 0 ? ObstructionState::CLEAR : ObstructionState::OBSTRUCTED;
            this->ratgdo_->received(obstruction_state);
        } else if (cmd.req == CommandType::TOGGLE_LIGHT_PRESS) {
            // motion was detected, or the light toggle button was pressed
            // either way it's ok to trigger motion detection
            if (this->light_state == LightState::OFF) {
                this->ratgdo_->received(MotionState::DETECTED);
            }
        } else if (cmd.req == CommandType::TOGGLE_DOOR_PRESS) {
            // wall button or remote: poll faster until a stop status (or the 60 s timeout)
            this->flags_.door_moving = true;
            this->door_moving_since_ = millis();
            this->ratgdo_->received(ButtonState::PRESSED);
        }
    }

    void Secplus1::apply_door_state(DoorState door_state)
    {
        if (this->maybe_door_state != door_state) {
            this->on_door_state_.trigger(door_state);
        }
        this->maybe_door_state = door_state;
        this->door_state = door_state;
        this->motor_ran_since_state_ = false;
        if (door_state == DoorState::STOPPED || door_state == DoorState::OPEN || door_state == DoorState::CLOSED) {
            this->flags_.door_moving = false;
        }
        this->ratgdo_->received(door_state);
    }

    // Local fix, 0x37 panels: the opener answers 0x38 when the door is open (12/52), closing
    // (04/54) or stopped (06/56), but mostly not when it is opening or closed. So silence plus the
    // bus's motor flag (40 80 running, 40 00 stopped) stands in for those two states.
    void Secplus1::infer_door_state_from_silence()
    {
        if (!this->flags_.is_0x37_panel) {
            return;
        }
        const DoorState s = this->door_state;
        if (this->flags_.motor_running) {
            // moving and silent: opening, but only from closed (a closing door answers 04)
            if (this->no_reply_count_ >= 2 && s == DoorState::CLOSED) {
                ESP_LOGD(TAG, "Inferred OPENING: motor running, %u queries unanswered", this->no_reply_count_);
                this->apply_door_state(DoorState::OPENING);
            }
            return;
        }
        if (millis() - this->motor_changed_at_ < 3000 || s == DoorState::CLOSED) {
            return;
        }
        // stopped and silent: closed. An open or stopped door answers every query, so it takes
        // more silence to overrule those states than closing, opening or unknown, and the door
        // cannot have closed unless the motor has run since. Without that, a quiet opener would
        // turn an open door into a false CLOSED; this way the worst case is a stale OPEN.
        const bool was_open = s == DoorState::OPEN || s == DoorState::STOPPED;
        if (was_open && !this->motor_ran_since_state_) {
            return;
        }
        const uint8_t needed = was_open ? 6 : 3;
        if (this->no_reply_count_ >= needed) {
            ESP_LOGD(TAG, "Inferred CLOSED: motor stopped, %u queries unanswered (was %s)", this->no_reply_count_, LOG_STR_ARG(DoorState_to_string(s)));
            this->apply_door_state(DoorState::CLOSED);
        }
    }

    bool Secplus1::do_transmit_if_pending()
    {
        auto cmd = this->pop_pending_tx();
        if (cmd) {
            this->enqueue_command_pair(cmd.value());
            this->transmit_byte(static_cast<uint32_t>(cmd.value()));
        }
        return cmd.has_value();
    }

    void Secplus1::enqueue_command_pair(CommandType cmd)
    {
        auto now = millis();
        if (cmd == CommandType::TOGGLE_DOOR_PRESS) {
            this->enqueue_transmit(CommandType::TOGGLE_DOOR_RELEASE, now + 500);
        } else if (cmd == CommandType::TOGGLE_LIGHT_PRESS) {
            this->enqueue_transmit(CommandType::TOGGLE_LIGHT_RELEASE, now + 500);
        } else if (cmd == CommandType::TOGGLE_LOCK_PRESS) {
            this->enqueue_transmit(CommandType::TOGGLE_LOCK_RELEASE, now + 3500);
        };
    }

    void Secplus1::enqueue_transmit(CommandType cmd, uint32_t time)
    {
        if (time == 0) {
            time = millis();
        }
        this->pending_tx_.push(TxCommand { cmd, time });
    }

    optional<CommandType> Secplus1::pending_tx()
    {
        if (this->pending_tx_.empty()) {
            return { };
        }
        auto cmd = this->pending_tx_.top();
        if (cmd.time > millis()) {
            return { };
        }
        return cmd.request;
    }

    optional<CommandType> Secplus1::pop_pending_tx()
    {
        auto cmd = this->pending_tx();
        if (cmd) {
            this->pending_tx_.pop();
        }
        return cmd;
    }

    void Secplus1::transmit_byte(uint32_t value)
    {
        bool enable_rx = (value == 0x38) || (value == 0x39) || (value == 0x3A);
        if (!enable_rx) {
            this->uart_.enableIntTx(false);
        }
        this->uart_.write(value);
        this->last_tx_ = millis();
        if (!enable_rx) {
            this->uart_.enableIntTx(true);
        }
        {
            uint8_t byte_val = static_cast<uint8_t>(value);
            char hex[format_hex_pretty_size(1)];
            ESP_LOGD(TAG, "[%d] Sent byte: [%s]", millis(), format_hex_pretty_to(hex, &byte_val, 1));
        }
    }

} // namespace secplus1
} // namespace esphome::ratgdo

#endif // PROTOCOL_SECPLUSV1
