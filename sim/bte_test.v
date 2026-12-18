                                begin
                                    next_state   = DATA;
                                    next_bit_cnt = 6'd8;
                                    next_byte_idx = 3'd0;
                                end
                            end
                            else
                            begin
                                /*
                                 * rx_dlc[0] is updated in the RX
                                 * datapath on this same clock edge,
                                 * so use the current bus sample for
                                 * the final DLC bit.
                                 */
                                if (rx_rtr ||
                                    ({rx_dlc[3:1], can_rx_sync} == 4'd0))
                                begin
                                    next_state   = CRC;
                                    next_bit_cnt = CRC_LEN;
                                end
                                else
                                begin
                                    next_state    = DATA;
                                    next_bit_cnt  = 6'd8;
                                    next_byte_idx = 3'd0;
                                end
                            end
                        end
                    end
                end

                /* =================================================
                 * DATA
                 * ================================================= */
                DATA:
                begin
                    if (!is_transmitting && !rx_bit_valid)
                    begin
                        next_state   = DATA;
                        next_bit_cnt = bit_cnt;
                    end
                    else if (is_transmitting && stuff_insert)
                    begin
                        next_state   = DATA;
                        next_bit_cnt = bit_cnt;
                    end
                    else if (bit_en)
                    begin
                        if (bit_cnt > 6'd1)
                        begin
                            next_bit_cnt = bit_cnt - 6'd1;
                        end
                        else
                        begin
                            if (is_transmitting)
                            begin
                                if ((byte_idx + 3'd1) >= dlc)
                                begin
                                    next_state   = CRC;
                                    next_bit_cnt = CRC_LEN;
                                end
                                else
                                begin
                                    next_state    = DATA;
                                    next_bit_cnt  = 6'd8;
                                    next_byte_idx = byte_idx + 3'd1;
                                end
                            end
                            else
                            begin
                                if ((byte_idx + 3'd1) >= rx_dlc)
                                begin
                                    next_state   = CRC;
                                    next_bit_cnt = CRC_LEN;
                                end
                                else
                                begin
                                    next_state    = DATA;
                                    next_bit_cnt  = 6'd8;
                                    next_byte_idx = byte_idx + 3'd1;
                                end
                            end
                        end
                    end
                end

                /* =================================================
                 * CRC
                 * ================================================= */
                CRC:
                begin
                    /*
                     * CRC field is itself stuffed.
                     * Stuff bits do not consume one of the 15 CRC
                     * logical positions.
                     */
                    if (!is_transmitting && !rx_bit_valid)
                    begin
                        next_state   = CRC;
                        next_bit_cnt = bit_cnt;
                    end
                    else if (is_transmitting && stuff_insert)
                    begin
                        next_state   = CRC;
                        next_bit_cnt = bit_cnt;
                    end
                    else if (bit_en)
                    begin
                        if (bit_cnt > 6'd1)
                        begin
                            next_bit_cnt = bit_cnt - 6'd1;
                        end
                        else
                        begin
                            next_state   = CRC_DELIM;
                            next_bit_cnt = 6'd1;
                        end
                    end
                end

                /* =================================================
                 * CRC DELIMITER
                 * ================================================= */
                CRC_DELIM:
                begin
                    if (bit_en)
                    begin
                        next_state   = ACK;
                        next_bit_cnt = 6'd1;
                    end
                end

                /* =================================================
                 * ACK
                 * ================================================= */
                ACK:
                begin
                    if (bit_en)
                    begin
                        next_state   = ACK_DELIM;
                        next_bit_cnt = 6'd1;
                    end
                end

                /* =================================================
                 * ACK DELIMITER
                 * ================================================= */
                ACK_DELIM:
                begin
                    if (bit_en)
                    begin
                        next_state   = EOF;
                        next_bit_cnt = EOF_LEN;
                    end
                end

                /* =================================================
                 * EOF
                 * ================================================= */
                EOF:
                begin
                    if (bit_en)
                    begin
                        if (bit_cnt > 6'd1)
                            next_bit_cnt = bit_cnt - 6'd1;
                        else
                        begin
                            next_state   = INTERMISSION;
                            next_bit_cnt = INTERMISSION_LEN;
                        end
                    end
                end

                /* =================================================
                 * INTERMISSION
                 * ================================================= */
                INTERMISSION:
                begin
                    if (bit_en)
                    begin
                        if (bit_cnt > 6'd1)
                            next_bit_cnt = bit_cnt - 6'd1;
                        else
                        begin
                            next_state           = IDLE;
                            next_bit_cnt         = 6'd0;
                            next_byte_idx        = 3'd0;
                            next_arb_phase       = 1'b0;
                            next_is_transmitting = 1'b0;
                            next_active_ide      = 1'b0;
                        end
                    end
                end

                /* =================================================
                 * ERROR FLAG
                 * ================================================= */
                ERROR_FLAG:
                begin
                    if (bit_en)
                    begin
                        if (bit_cnt > 6'd1)
                            next_bit_cnt = bit_cnt - 6'd1;
                        else
                        begin
                            next_state   = WAIT_RECESSIVE;
                            next_bit_cnt = 6'd1;
                        end
                    end
                end

                /* =================================================
                 * WAIT RECESSIVE
                 * ================================================= */
                WAIT_RECESSIVE:
                begin
                    /*
                     * Stay here while the bus is dominant.
                     * Do not generate another error flag merely
                     * because the current bit is still dominant.
                     */
                    if (can_rx_sync == 1'b0)
                    begin
                        next_state   = WAIT_RECESSIVE;
                        next_bit_cnt = 6'd1;
                    end
                    else if (bit_en)
                    begin
                        next_state   = ERROR_DELIM;
                        next_bit_cnt = ERROR_DELIM_LEN;
                    end
                end

                /* =================================================
                 * ERROR DELIMITER
                 * ================================================= */
                ERROR_DELIM:
                begin
                    if (bit_en)
                    begin
                        if (bit_cnt > 6'd1)
                            next_bit_cnt = bit_cnt - 6'd1;
                        else
                        begin
                            next_state   = INTERMISSION;
                            next_bit_cnt = INTERMISSION_LEN;
                        end
                    end
                end

                /* =================================================
                 * RX ONLY
                 * ================================================= */
                RX_ONLY:
                begin
                    /*
                     * Arbitration loser remains a receiver and
                     * follows the remainder of the frame.
                     *
                     * RX_ONLY uses the exact same logical-bit
                     * accounting as ARBITRATION, including:
                     *   - stuff-bit hold
                     *   - phase 0 IDE resolution
                     *   - extended phase 1
                     */
                    next_is_transmitting = 1'b0;

                    if (!rx_bit_valid)
                    begin
                        next_state   = RX_ONLY;
                        next_bit_cnt = bit_cnt;
                    end
                    else if (bit_en)
                    begin
                        if (!arb_phase)
                        begin
                            if (bit_cnt > 6'd1)
                            begin
                                next_bit_cnt = bit_cnt - 6'd1;
                            end
                            else
                            begin
                                /*
                                 * IDE is the final phase-0 bit.
                                 * Use the current sampled bus value,
                                 * not stale rx_ide.
                                 */
                                next_active_ide = can_rx_sync;

                                if (can_rx_sync)
                                begin
                                    next_arb_phase = 1'b1;
                                    next_bit_cnt   = ARB_PHASE2_LEN;
                                end
                                else
                                begin
                                    next_arb_phase = 1'b0;
                                    next_state     = CONTROL;
                                    next_bit_cnt   = CTRL_LEN_STD;
                                end
                            end
                        end
                        else
                        begin
                            if (bit_cnt > 6'd1)
                            begin
                                next_bit_cnt = bit_cnt - 6'd1;
                            end
                            else
                            begin
                                next_state      = CONTROL;
                                next_bit_cnt    = CTRL_LEN_EXT;
                                next_arb_phase  = 1'b0;
                                next_active_ide = 1'b1;
                            end
                        end
                    end
                end

                default:
                begin
                    next_state           = IDLE;
                    next_bit_cnt         = 6'd0;
                    next_byte_idx        = 3'd0;
                    next_arb_phase       = 1'b0;
                    next_is_transmitting = 1'b0;
                    next_active_ide      = 1'b0;
                end

            endcase
        end
    end

endmodule

