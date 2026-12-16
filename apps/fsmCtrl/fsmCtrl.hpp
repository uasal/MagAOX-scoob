/** \file fsmCtrl.hpp
 * \brief The MagAO-X XXXXXX header file
 *
 * \ingroup fsmCtrl_files
 */

#pragma once

#include "../../libMagAOX/libMagAOX.hpp" //Note this is included on command line to trigger pch
#include "../../magaox_git_version.h"

#include <string.h>
#include <stdio.h>
#include <cmath>  // For pow(), cos() and M_PI

#include <atomic>
#include <chrono>
#include <iomanip>
#include <limits>
#include <mutex>
#include <thread>
#include <iostream>
using namespace std;

#include <pthread.h>

typedef MagAOX::app::MagAOXApp<true> MagAOXAppT; // This needs to be before the other header files for logging to work in other headers

#include "conversion.hpp"
#include "fsmCommands.hpp"
// #include "binaryUart.hpp"
// #include "cGraphPacket.hpp"
// #include "linux_pinout_client_socket.hpp"
// #include "linux_pinout_uart.hpp"
// #include "socket.hpp"
// #include "IUart.h"

/** \defgroup fsmCtrl
 * \brief Application to interface with ESC FSM
 *
 * <a href="../handbook/operating/software/apps/XXXXXX.html">Application Documentation</a>
 *
 * \ingroup apps
 *
 */

/** \defgroup fsmCtrl_files
 * \ingroup fsmCtrl
 */

namespace MagAOX
{
  namespace app
  {

    /// The MagAO-X ESC FSM interface
    /**
     * \ingroup fsmCtrl
     */
    class fsmCtrl : public MagAOXApp<true>, public dev::telemeter<fsmCtrl>, public dev::shmimMonitor<fsmCtrl>, public dev::summerDevice<fsmCtrl>
    {

      // Give the test harness access.
      friend class fsmCtrl_test;

      friend class dev::telemeter<fsmCtrl>;
      typedef dev::telemeter<fsmCtrl> telemeterT;

      friend class dev::shmimMonitor<fsmCtrl>;

      friend class dev::summerDevice<fsmCtrl>;

    protected:
      /** \name Constants
       *@{
       */
      const std::string DACS = "dacs";
      const std::string VOLTAGES = "voltages";
      const std::string TTP = "ttp";
      const std::string SHMIM = "shmim";
      const std::string INDI = "indi";
      const std::string LOCALHOST = "127.0.0.1";
      const std::string USB0 = "/dev/ttyUSB0";
      const double ADC_MAX_RATE = 500.0;     ///< Hard upper limit on the ADC stream polling rate [Hz]
      const double ADC_REPLY_TIMEOUT = 0.050; ///< Time to wait for an ADC reply before skipping the frame [s]
      const double CONFIG_REPLY_TIMEOUT = 0.200; ///< Time to wait for a configuration register reply [s]
      const double INVALID_PACKET_LOG_INTERVAL = 10.0; ///< Minimum time between invalid packet warnings [s]
      ///@}

      /** \name Configurable Parameters
       *@{
       */
      // // Connection parameters
      // std::string type;
      // std::string PortName;
      // int nHostPort = 66873; // 65536 + 1337 ; socket-specific
      // uint32_t BaudRate = 115200; // serial-port-specific

      // Telemeter callback parameters
      int period_s;

      // Safe operating range parameters
      double m_dac1_min;
      double m_dac1_max;
      double m_dac2_min;
      double m_dac2_max;
      double m_dac3_min;
      double m_dac3_max;

      // Conversion parameters
      double D_per_V;
      double m_B;
      double m_L;      
      double m_voltage_max = 100.0; // in volts
      double m_stroke_max = 10.0; // in micrometers
      double m_v = (4.096 / (std::pow(2.0, 24))) * 60;
      double d_piston = 5.0; // in micrometers 

      // Shmim size
      double width = 1; // shm size
      double height = 3; // shm size

      // input parameters
      std::string kw_name = "inputType";
      std::string m_inputType;
      std::string m_inputToggle;

      // here add parameters which will be config-able at runtime
      ///@}

      // char Buffer[4096];
      // CGraphPacket PacketProtocol;
      // std::unique_ptr<IUart> LocalPortPinout;
      // std::unique_ptr<BinaryUart> UartParser;
      uint32_t targetSetpoints[3];

      double m_dac1{0};
      double m_dac2{0};
      double m_dac3{0};

      double m_adc1{0};
      double m_adc2{0};
      double m_adc3{0};

      /** \name ADC Stream
       *@{
       */
      std::string m_adcShmimName; ///< Name of ADC output shmim. Defaults to <configName>_adcs.
      std::atomic<double> m_adcStreamRate{0}; ///< ADC polling rate [Hz]. 0 turns the stream off. Can be set in config and from INDI.
      bool m_adcStreamAvailable{false}; ///< True if the ADC shmim was created. If false, non-zero rates are rejected.

      IMAGE m_adcImage; ///< The ADC output shmim.
      bool m_adcImageOpen{false}; ///< True once m_adcImage has been created and must be destroyed at shutdown.

      // ADC stream statistics. Used only by the ADC thread.
      uint64_t m_adcPolls{0}; ///< ADC requests sent.
      uint64_t m_adcOnTime{0}; ///< Replies received within ADC_REPLY_TIMEOUT.
      uint64_t m_adcTimeouts{0}; ///< Requests with no reply within ADC_REPLY_TIMEOUT.
      uint64_t m_adcLate{0}; ///< Replies that arrived after their request timed out (or were unexpected).
      uint64_t m_adcNewData{0}; ///< Replies with NumAccums > 0 (i.e. new readings) are written to the shmim.
      uint64_t m_adcNoData{0}; ///< Replies with no new readings (NumAccums = 0) are not written.
      double m_adcRttMinMs{0}; ///< Shortest on-time reply time [ms].
      double m_adcRttMaxMs{0}; ///< Longest on-time reply time [ms].
      double m_adcRttSumMs{0}; ///< Sum of on-time reply times [ms].
      double m_adcLateMaxMs{0}; ///< Longest reply time for late replies caught while settling after a timeout [ms].
      std::chrono::steady_clock::time_point m_adcStatsStart; ///< Start of the current reporting interval.
      uint64_t m_adcLastSeenCount{0}; ///< AdcsQuery already accounted for reply count; any increase is a late or unrequested reply.

      /// Serializes access to the fsm serial link.
      /** Acquire after m_indiMutex; never acquire m_indiMutex while holding this.
       */
      std::mutex m_serialMutex;

      uint64_t m_invalidPacketsLogged{0}; ///< Invalid packets already included in a warning. Protected by m_serialMutex.
      std::chrono::steady_clock::time_point m_invalidPacketLogTime; ///< Time of the last invalid packet warning. Protected by m_serialMutex.

      std::thread m_adcThread; ///< The ADC polling thread.
      bool m_adcThreadInit{true}; ///< Synchronizer so the ADC thread waits until threadStart has finished initializing it.
      pid_t m_adcThreadID{0}; ///< ADC thread PID.

      pcf::IndiProperty m_adcThreadProp; ///< INDI property publishing the ADC thread details.
      ///@}

    private:
      dev::sdevQuery *telemetryQuery = new TelemetryQuery();
      dev::sdevQuery *adcsQuery = new AdcsQuery();
      dev::sdevQuery *dacsQuery = new DacsQuery();
      ConfigRegisterQuery *adcConfigQuery = new ConfigRegisterQuery(CGraphPayloadTypeFSMAdcConfigRegister, "AdcConfigRegister");
      ConfigRegisterQuery *accumConfigQuery = new ConfigRegisterQuery(CGraphPayloadTypeFSMAccumulatorConfigRegister, "AccumulatorConfigRegister");
      ConfigRegisterQuery *hwConfigQuery = new ConfigRegisterQuery(CGraphPayloadTypeFSMHardwareConfigRegister, "HardwareControlRegister");
      std::vector<dev::sdevQuery*> customQueries = { telemetryQuery, adcsQuery, dacsQuery, adcConfigQuery, accumConfigQuery, hwConfigQuery };

    protected:
      /** \name Configuration Registers
       *@{
       */

      /** Layouts from firmware include/cgraph/CGraphCommon.hpp (AdcConfigRegister, AccumulatorConfigRegister) and
       * include/cgraph/CGraphFSMHardwareInterface.hpp (CGraphFSMHardwareControlRegister).
       */
      struct ConfigField
      {
        std::string name;           ///< Name of the setting, used as both the [fsm] config key and the INDI property name.
        ConfigRegisterQuery *query; ///< The register this setting is from.
        uint8_t shift;              ///< Position of the setting's lowest bit in the register.
        uint8_t width;              ///< Number of bits in the setting (at most 16).
        uint16_t min;               ///< Lower bound.
        uint16_t max;               ///< Upper bound.
        pcf::IndiProperty *indiP;   ///< INDI property showing the setting.
        bool toggle;                ///< True if shown as an INDI on/off toggle switch, false if as a current/target number.
        int configValue{-1};        ///< Value from the config file. -1 if not set.
        int currentValue{-1};       ///< Last value reported by the fsm. -1 until read.
      };

      /// A/D clock divider: A/D rate = 102 MHz / (divider + 1). For now, data is garbage below ~203.
      ConfigField m_adcClkDivider{"adc_clk_divider", adcConfigQuery, 0, 16, 203, 65535, &m_indiP_adcClkDivider, false};

      /// Number of samples the A/D averages internally per result.
      ConfigField m_adcSamplesToAverage{"adc_samples_to_average", adcConfigQuery, 16, 16, 1, 65535, &m_indiP_adcSamplesToAverage, false};

      /// Maximum A/D results the FPGA accumulates between reads (ControlAdcMaxAccums).
      /// The upper half (MonitorAdcMaxAccums, for the telemetry A/D) is preserved on write.
      ConfigField m_adcMaxAccums{"adc_max_accums", accumConfigQuery, 0, 16, 1, 65535, &m_indiP_adcMaxAccums, false};

      /// A/D chopping (ChopEn, bit 15 of the hardware control register).
      ConfigField m_chop{"chop", hwConfigQuery, 15, 1, 0, 1, &m_indiP_chop, true};

      std::vector<ConfigField *> m_configFields{&m_adcClkDivider, &m_adcSamplesToAverage, &m_adcMaxAccums, &m_chop};

      uint32_t m_hwStatus{0};     ///< Last hardware control register value read from the fsm.
      bool m_hwStatusValid{false}; ///< True once m_hwStatus has been read since connecting.

      /// Protects m_hwStatus and m_hwStatusValid
      std::mutex m_hwStatusMutex;
      ///@}

    protected:
      // INDI properties
      pcf::IndiProperty m_indiP_val1;
      pcf::IndiProperty m_indiP_val2;
      pcf::IndiProperty m_indiP_val3;
      pcf::IndiProperty m_indiP_dac1;
      pcf::IndiProperty m_indiP_dac2;
      pcf::IndiProperty m_indiP_dac3;
      pcf::IndiProperty m_indiP_adc1;
      pcf::IndiProperty m_indiP_adc2;
      pcf::IndiProperty m_indiP_adc3;
      pcf::IndiProperty m_indiP_conversion_factors;
      pcf::IndiProperty m_indiP_input;
      pcf::IndiProperty m_indiP_query;
      pcf::IndiProperty m_indiP_adcStreamRate; ///< ADC stream polling rate [Hz]. 0 is off.
      pcf::IndiProperty m_indiP_adcStreamName; ///< Read-only name of the ADC shmim.
      pcf::IndiProperty m_indiP_adcClkDivider; ///< A/D clock divider.
      pcf::IndiProperty m_indiP_adcSamplesToAverage; ///< A/D samples averaged per result.
      pcf::IndiProperty m_indiP_adcMaxAccums; ///< Max A/D results accumulated between reads.
      pcf::IndiProperty m_indiP_chop; ///< A/D chopping on/off (toggle).
      pcf::IndiProperty m_indiP_hwStatus; ///< Read-only: the named bits of the hardware control register.

    public:
      INDI_NEWCALLBACK_DECL(fsmCtrl, m_indiP_val1);
      INDI_NEWCALLBACK_DECL(fsmCtrl, m_indiP_val2);
      INDI_NEWCALLBACK_DECL(fsmCtrl, m_indiP_val3);
      INDI_NEWCALLBACK_DECL(fsmCtrl, m_indiP_dac1);
      INDI_NEWCALLBACK_DECL(fsmCtrl, m_indiP_dac2);
      INDI_NEWCALLBACK_DECL(fsmCtrl, m_indiP_dac3);
      // INDI_NEWCALLBACK_DECL(fsmCtrl, m_indiP_adc1);
      // INDI_NEWCALLBACK_DECL(fsmCtrl, m_indiP_adc2);
      // INDI_NEWCALLBACK_DECL(fsmCtrl, m_indiP_adc3);
      INDI_NEWCALLBACK_DECL(fsmCtrl, m_indiP_conversion_factors);
      INDI_NEWCALLBACK_DECL(fsmCtrl, m_indiP_input);
      INDI_NEWCALLBACK_DECL(fsmCtrl, m_indiP_query);
      INDI_NEWCALLBACK_DECL(fsmCtrl, m_indiP_adcStreamRate);
      INDI_NEWCALLBACK_DECL(fsmCtrl, m_indiP_adcClkDivider);
      INDI_NEWCALLBACK_DECL(fsmCtrl, m_indiP_adcSamplesToAverage);
      INDI_NEWCALLBACK_DECL(fsmCtrl, m_indiP_adcMaxAccums);
      INDI_NEWCALLBACK_DECL(fsmCtrl, m_indiP_chop);

    public:
      /// Default c'tor.
      fsmCtrl();

      /// D'tor, declared and defined for noexcept.
      ~fsmCtrl() noexcept
      {
      }

      virtual void setupConfig();

      /// Implementation of loadConfig logic, separated for testing.
      /** This is called by loadConfig().
       */
      int loadConfigImpl(mx::app::appConfigurator &_config /**< [in] an application configuration from which to load values*/);

      virtual void loadConfig();

      /// Startup function
      /** Set up INDI props & other startup prep
       *
       */
      virtual int appStartup();

      /// Implementation of the logic for fsmCtrl.
      /**
       * \returns 0 on no critical error
       * \returns -1 on an error requiring shutdown
       */
      virtual int appLogic();

      /// Shutdown the app.
      /**
       *
       */
      virtual int appShutdown();

      const std::vector<dev::sdevQuery*>& getQueries() const override;

      // /**
      //  * @brief Request fsm telemetry
      //  *
      //  * Wrapper that calls query() with instance of TelemetryQuery.
      //  * Response is stored in instance's Telemetry member.
      //  * It returns fsm telemetry that is logged every 10s by the telemeter.
      //  * Output in /opt/telem/fsmCtrl_xxxxx.bintel
      //  */
      // void queryTelemetry();

      /**
       * @brief Request fsm's ADC values
       *
       * Wrapper that calls query() with instance of AdcsQuery.
       * Response is stored in instance's AdcVals member.
       * Response is also logged in /opt/logs/fsmCtrl_xxxxxx.binlog
       */
      void receiveAdcs();

      /**
       * @brief Request fsm's DAC values
       *
       * Wrapper that calls query() with instance of DacsQuery.
       * Response is stored in instance's DacSetpoints member.
       * Response is also logged in /opt/logs/fsmCtrl_xxxxxx.binlog
       */
      void receiveDacs();

      // /**
      //  * @brief Request fsm's telemetry
      //  *
      //  * Wrapper that calls query() with instance of TelemetryQuery.
      //  * Response is stored in instance's DacSetpoints member.
      //  * Response is also logged in /opt/tele/fsmCtrl_xxxxxx.binlog
      //  */
      // void receiveTelemetry();

      /**
       * @brief Set fsm's DACs values to those in the argument.
       *
       * Wrapper that calls query() with instance of DacsQuery and
       * three new values for the DACs.
       * Response is stored in instance's DacSetpoints member.
       * Response is also logged in /opt/tele/fsmCtrl_xxxxxx.binlog
       *
       * @param Setpoints pointer to an array of three uint32_t values
       */
      int setDacs(uint32_t *);

      /** @brief Set the fsm's DACs from an INDI command, then publish the new values to the INDI val properties.
       *
       *  \returns the result of setDacs()
       */
      int setDacsFromIndi(uint32_t *dacs /**< [in] the three DAC values to set */);

      // /**
      //  * @brief Query interface for the fsm
      //  *
      //  * Function that sends a command packet to the fsm.
      //  *
      //  * @param pztQuery pointer to a class inheriting from PZTQuery (see fsmCommands.hpp)
      //  */
      // void query(PZTQuery *);

      /**
       * @brief Function that listens for responses from the fsm
       *
       * Function that checks for a response from the fsm and processes it.
       * If a response is received it processes the response as appropriate for the
       * command sent.
       *
       * @param pztQuery pointer to a class inheriting from PZTQuery (see fsmCommands.hpp)
       */
      void receive() override;

      /**
       * @brief Utility function that sets 'current' INDI values, if updated
       *
       * Function that takes the values in m_dac1, m_dac2 and m_dac3, transforms them
       * (if necessary) to the type specified by m_inputType and updates the corresponding
       * INDI parameter's 'current' value.
       */
      void updateINDICurrentParams();

      /** \name Serial Link Access
       *
       * All fsmCtrl traffic on the fsm serial link goes through here, so that m_serialMutex serializes it.
       * @{
       */

      /// Send a query to the fsm while holding m_serialMutex.
      void lockedQuery(dev::sdevQuery *query /**< [in] the query to send */,
                       bool logIt = true /**< [in] if true, log the query's endLog text as summerDevice::query does */);

      /// Process pending input from the fsm while holding m_serialMutex.
      /** Only runs the base summerDevice::receive(), which routes complete replies to their queries.
       * Does not update INDI or the m_adc and m_dac members.
       */
      void lockedRawReceive();

      /// Log a warning if packets from the fsm were rejected since the last warning.
      /** Logs at most once per INVALID_PACKET_LOG_INTERVAL. Call while holding m_serialMutex.
       */
      void reportInvalidPackets();

      /// Wait for a reply to a query, processing input until the query's reply counter changes.
      /** The serial lock is only held while processing input, not while waiting between checks.
       *
       * \returns 0 if a reply arrived
       * \returns 1 on timeout
       * \returns -1 if the app is shutting down
       */
      int waitForReply(const std::atomic<uint64_t> &counter /**< [in] the query's reply counter */,
                       uint64_t startCount /**< [in] the counter value before the request was sent */,
                       double timeout /**< [in] how long to wait [s] */);
      ///@}

      /** \name ADC Stream
       *
       * Poll continuously the ADCs into a shmim.
       * @{
       */

      /// Check whether an ADC stream rate is acceptable.
      /**
       * \returns true if rate is finite and in [0, ADC_MAX_RATE]
       * \returns false otherwise
       */
      bool adcRateValid(double rate /**< [in] the requested rate [Hz] */);

      /// Create the ADC output shmim, with the same shape as the command shmim.
      /** If the configured shape has fewer than 3 pixels, the stream is not created, a warning is logged, and the
       * ADC stream is disabled.
       *
       * \returns 0 on success, or if the stream is disabled because of its shape
       * \returns -1 on error
       */
      int createAdcStream();

      /// Write one set of ADC values to the ADC shmim and notify readers.
      void writeAdcStream(const float *vals /**< [in] the 3 ADC values [V] */,
                          const timespec &sendTime /**< [in] time the ADC request was sent */,
                          const timespec &recvTime /**< [in] time the ADC reply was detected */);

      /// Convert ADC to volts.
      /**
       * \returns the average voltage over the accumulated samples
       * \returns NaN if the accumulator holds no samples
       */
      static double adcToVolts(const AdcAccumulator &acc /**< [in] the values returned by the fsm */);

      /// Starter for the ADC thread. Calls adcThreadExec.
      static void adcThreadStart(fsmCtrl *f /**< [in] a pointer to an fsmCtrl instance (normally this) */);

      /// ADC thread main loop. Polls the ADCs at m_adcStreamRate while the fsm is OPERATING or READY.
      void adcThreadExec();

      /// Request ADCs once: send a request, wait for the reply, and write the result to the shmim.
      /** On a timeout, waits up to one more ADC_REPLY_TIMEOUT for the late reply and drains it.
       *
       * \returns 0 on success, or if the poll was abandoned because of shutdown
       * \returns 1 if no reply arrived within ADC_REPLY_TIMEOUT (frame skipped)
       */
      int pollAdcs();

      /// Reset the ADC statistics and start a new reporting interval.
      void resetAdcStats();

      /** @brief Log a summary of the ADC statistics if the reporting interval (5 s) has ended, then reset them.
       */
      void reportAdcStats();
      ///@}

      /** \name Configuration Registers
       *
       * Read and set settings in the configuration registers.
       * @{
       */

      /// Read or write a configuration register.
      /**
       * \returns 0 on success, with the register value in readback
       * \returns -1 if no reply arrived within CONFIG_REPLY_TIMEOUT
       */
      int configTransaction(ConfigRegisterQuery *query /**< [in] the register's query */,
                            const uint32_t *writeValue /**< [in] the value to write, or nullptr to only read */,
                            uint32_t &readback /**< [out] the register value reported by the fsm */);

      /// Extract a setting's bit field from a register value.
      /**
       * \returns the setting's value
       */
      static uint16_t configFieldValue(const ConfigField &f /**< [in] the setting */,
                                       uint32_t reg /**< [in] the register value */);

      /// Replace a setting's bit field in a register value, keeping all other bits.
      /**
       * \returns the new register value
       */
      static uint32_t configFieldReplace(const ConfigField &f /**< [in] the setting */,
                                         uint32_t reg /**< [in] the current register value */,
                                         uint16_t value /**< [in] the new value for the setting */);

      /// Read a setting.
      /**
       * \returns 0 on success
       * \returns -1 on error
       */
      int readConfigField(const ConfigField &f /**< [in] the setting */,
                          uint16_t &value /**< [out] the value reported by the fsm */);

      /// Write a setting to the fsm: read the register, replace the setting's bits, write, and check the readback.
      /**
       * \returns 0 on success
       * \returns -1 on error
       */
      int writeConfigField(const ConfigField &f /**< [in] the setting */,
                           uint16_t value /**< [in] the value to write */,
                           uint16_t &readback /**< [out] the value reported after the write */);

      /// Apply any configured settings, read all of them back into INDI, and read the hardware status. Called on connect.
      void initConfigFields();

      /// Record a reported setting's value and publish it to INDI.
      void updateConfigFieldIndi(ConfigField &f /**< [in] the setting */,
                                 uint16_t value /**< [in] the value reported */);

      /// Create and register a setting's INDI property.
      /**
       * \returns 0 on success
       * \returns -1 on error (logged)
       */
      int registerConfigFieldIndi(ConfigField &f /**< [in] the setting */,
                                  int (*callback)(void *, const pcf::IndiProperty &) /**< [in] the property's INDI callback */);

      /// Shared handler for the setting INDI callbacks: validate the request, write it, and publish the readback.
      /**
       * \returns 0 on success
       * \returns -1 on error (logged)
       */
      int newCallBack_configField(ConfigField &f /**< [in] the setting */,
                                  const pcf::IndiProperty &ipRecv /**< [in] the INDI property received */);

      /// Read the hardware control register, publish its named bits to INDI and log a warning if a fault bit changed.
      /**
       * \returns 0 on success
       * \returns -1 on error
       */
      int refreshHwStatus();
      ///@}

      /** \name Telemeter Interface
       *
       * @{
       */
      /**
       * @brief Required by Telemeter Interface
       *
       * \returns 0 on succcess
       * \returns -1 on error
       */
      int checkRecordTimes();

      /**
       * @brief Required by Telemeter Interface
       *
       * @param telem_fsm_ptr pointer to telem_fsm flatbuffer_log structure describing telem inputs & outputs
       * \returns 0 on succcess
       * \returns -1 on error
       */
      int recordTelem(const telem_fsm *);

      /**
       * @brief Required by Telemeter Interface
       *
       * @param force boolean; Telemetry is recorded every m_maxInterval (default value of 10) seconds.
       *  If 'true', force telemetry record outside of interval.
       * \returns 0 on succcess
       */
      int recordFsm(bool force = false);
      ///@}

      /** \name shmim Monitor Interface
       *
       * @{
       */

      /**
       * @brief Required by smimMonitor Interface
       * Called after shmimMonitor connects to the fsm stream.
       *
       * \returns 0 on success
       * \returns -1 if incorrect size or data type in stream.
       */
      int allocate(const dev::shmimT &sp);

      /**
       * @brief Required by smimMonitor Interface
       * Called by shmimMonitor when a new fsm command is available.
       *
       * \returns 0 on success
       * \returns -1 if incorrect size or data type in stream.
       */
      int processImage(void *curr_src,
                       const dev::shmimT &sp);

      /**
       * @brief Send to fsm new DAC values from shmim
       *
       * Called as part of processImage.
       * Checks shmim has an inputType keyword and that its value is 'dacs', 'voltages' or 'ttp'.
       * Updates INDI input.type property, if different.
       * Updates corresponding INDI 'target' values with shmim values.
       * Converts shmim values from specified inputType to DACs.
       * Calls setDacs function with new DAC values.
       *
       * \returns 0 on success
       * \returns -1 if incorrect size or data type in stream.
       */
      int commandFSM(void *curr_src);

      /**
       * @brief Checks if shmim exists
       *
       * \returns true if shmim exists
       * \returns false otherwise
       */
      bool streamExists();

      /**
       * @brief Checks if shmim has expected size & keyword. If it doesn't deletes it.
       *
       * \returns 0 on success
       * \returns -1 on failure
       */
      int validateStream();

      /**
       * @brief Create shmim if it doesn't exist
       *
       * \returns 0 on success
       * \returns -1 on failure
       */
      int createStream();
      ///@}
    };

    // fsmCtrl::fsmCtrl() : MagAOXApp(MAGAOX_CURRENT_SHA1, MAGAOX_REPO_MODIFIED), LocalPortPinout(nullptr), UartParser(nullptr)
    fsmCtrl::fsmCtrl() : MagAOXApp(MAGAOX_CURRENT_SHA1, MAGAOX_REPO_MODIFIED)
    {
      m_powerMgtEnabled = true;
      m_getExistingFirst = true; // get existing shmim (??? should or shouldn't)
      return;
    }

    void fsmCtrl::setupConfig()
    {
      dev::summerDevice<fsmCtrl>::setupConfig(config);
      shmimMonitor::setupConfig(config);

      // config.add("parameters.connection_type", "", "parameters.connection_type", argType::Required, "parameters", "connection_type", false, "string", "The type of connection: serial_port or socket.");
      config.add("parameters.period_s", "", "parameters.period_s", argType::Optional, "parameters", "period_s", false, "int", "The period of telemetry queries to the fsm.");

      // config.add("socket.client_entrance_ip", "", "socket.client_entrance_ip", argType::Optional, "socket", "client_entrance_ip", false, "string", "The IP address on the client machine that the tunnel is set up from.");
      // config.add("socket.host_port", "", "socket.host_port", argType::Optional, "socket", "host_port", false, "int", "The port at which the fsm driver is listening for connections.");
      
      // config.add("serial_port.port_address", "", "serial_port.port_address", argType::Optional, "serial_port", "port_address", false, "string", "The address where the client machine is connected to.");
      // config.add("serial_port.baud_rate", "", "serial_port.baud_rate", argType::Optional, "serial_port", "baud_rate", false, "int", "The baud rate for the serial port.");

      config.add("fsm.B", "", "fsm.B", argType::Optional, "fsm", "B", false, "double", "Baseline distance of the three piezos. Defaults to (L * cos(30deg)).");
      config.add("fsm.L", "", "fsm.L", argType::Optional, "fsm", "L", false, "double", "Distance between FSM piezo actuators. In units of micrometers. Defaults to 12000 micrometers.");
      config.add("fsm.v", "", "fsm.v", argType::Required, "fsm", "v", false, "double", "Conversion factor for converting from voltages to dacs.");
      config.add("fsm.dac1_min", "", "fsm.dac1_min", argType::Optional, "fsm", "dac1_min", false, "double", "Min safe value for dac1. Defaults to 0.");
      config.add("fsm.dac1_max", "", "fsm.dac1_max", argType::Optional, "fsm", "dac1_max", false, "double", "Max safe value for dac1. Defaults to voltage max conversion.");
      config.add("fsm.dac2_min", "", "fsm.dac2_min", argType::Optional, "fsm", "dac2_min", false, "double", "Min safe value for dac2. Defaults to 0.");
      config.add("fsm.dac2_max", "", "fsm.dac2_max", argType::Optional, "fsm", "dac2_max", false, "double", "Max safe value for dac2. Defaults to voltage max conversion.");
      config.add("fsm.dac3_min", "", "fsm.dac3_min", argType::Optional, "fsm", "dac3_min", false, "double", "Min safe value for dac3. Defaults to 0.");
      config.add("fsm.dac3_max", "", "fsm.dac3_max", argType::Optional, "fsm", "dac3_max", false, "double", "Max safe value for dac3. Defaults to voltage max conversion.");
      config.add("fsm.voltage_max", "", "fsm.voltage_max", argType::Optional, "fsm", "voltage_max", false, "double", "Max voltage safe value in volts. Defaults to 100.");
      config.add("fsm.stroke_max", "", "fsm.stroke_max", argType::Optional, "fsm", "stroke_max", false, "double", "Max stroke value in micrometers. Defaults to 10.");
      config.add("fsm.adc_clk_divider", "", "fsm.adc_clk_divider", argType::Optional, "fsm", "adc_clk_divider", false, "int", "A/D clock divider: A/D rate = 102 MHz / (adc_clk_divider + 1). Range 203-65535 (fsm default 255). If set, applied at every connect. Can be updated via INDI adc_clk_divider.");
      config.add("fsm.adc_samples_to_average", "", "fsm.adc_samples_to_average", argType::Optional, "fsm", "adc_samples_to_average", false, "int", "Number of samples the A/D averages internally per result; lower is faster but noisier. Range 1-65535 (fsm default 65535). If set, applied at every connect. Can be updated via INDI adc_samples_to_average.");
      config.add("fsm.adc_max_accums", "", "fsm.adc_max_accums", argType::Optional, "fsm", "adc_max_accums", false, "int", "Maximum A/D results the fsm accumulates between reads. Range 1-65535 (fsm default 255). If set, applied at every connect. Can be updated via INDI adc_max_accums.");
      config.add("fsm.chop", "", "fsm.chop", argType::Optional, "fsm", "chop", false, "int", "A/D chopping: 1 = on, 0 = off (fsm default on). If set, applied at every connect. Can be updated via INDI chop.");

      // shmim parameters
      config.add("shmimMonitor.shmimName", "", "shmimMonitor.shmimName", argType::Required, "shmimMonitor", "shmimName", false, "string", "The name of the ImageStreamIO shared memory image. Will be used as /tmp/<shmimName>.im.shm. Default is fsm");

      config.add("shmimMonitor.width", "", "shmimMonitor.width", argType::Required, "shmimMonitor", "width", false, "string", "The width of the FSM in actuators.");
      config.add("shmimMonitor.height", "", "shmimMonitor.height", argType::Required, "shmimMonitor", "height", false, "string", "The height of the FSM in actuators.");

      config.add("input.type", "", "input.type", argType::Optional, "input", "type", false, "string", "The type of values that the shmim contains. Can be 'dacs', 'voltages' or 'ttp'. Defaults to voltages.");
      config.add("input.toggle", "", "input.toggle", argType::Optional, "input", "toggle", false, "string", "Where the input comes from. Can be 'shmim', 'indi'. Defaults to shmim.");

      config.add("adcStream.rate", "", "adcStream.rate", argType::Optional, "adcStream", "rate", false, "double", "ADC stream polling rate in Hz. 0 (the default) means off. Can be updated via INDI adc_stream_rate.");
      config.add("adcStream.shmimName", "", "adcStream.shmimName", argType::Optional, "adcStream", "shmimName", false, "string", "Name of the ADC output shmim. Defaults to <configName>_adcs.");
      telemeterT::setupConfig(config);
    }

    int fsmCtrl::loadConfigImpl(mx::app::appConfigurator &_config)
    {
      /// CONNECTION PARAMETERS ///
      // _config(type, "parameters.connection_type");
      _config(period_s, "parameters.period_s");
      log<text_log>("Loading config");

      // if (type == "socket")
      // {
      //   PortName = LOCALHOST;
      //   _config(PortName, "socket.client_entrance_ip");
      //   _config(nHostPort, "socket.host_port");

      //   fsmCtrl::LocalPortPinout = std::make_unique<linux_pinout_client_socket>();
      // }
      // else // defaulting to serial_port
      // {
      //   PortName = USB0;
      //   _config(PortName, "serial_port.port_address");
      //   _config(BaudRate, "serial_port.baud_rate");

      //   fsmCtrl::LocalPortPinout = std::make_unique<linux_pinout_uart>();
      // }
      // // Since LocalPortPinout is now initialized, can also initialize UartParser
      // initUartParser();

      /// CONVERSTION PARAMETERS ///
      _config(m_L, "fsm.L");
      m_B = m_L * cos(30 * (M_PI / 180.0));
      _config(m_B, "fsm.B");

      _config(m_v, "fsm.v");
      _config(m_voltage_max, "fsm.voltage_max");
      _config(m_stroke_max, "fsm.stroke_max");

      D_per_V = m_stroke_max / m_voltage_max;
      m_dac1_min = m_dac2_min = m_dac3_min = 0;
      m_dac1_max = m_dac2_max = m_dac3_max = vi_to_daci(m_voltage_max, m_v);

      /// DAC RANGE PARAMETERS ///
      _config(m_dac1_min, "fsm.dac1_min");
      _config(m_dac1_max, "fsm.dac1_max");
      _config(m_dac2_min, "fsm.dac2_min");
      _config(m_dac2_max, "fsm.dac2_max");
      _config(m_dac3_min, "fsm.dac3_min");
      _config(m_dac3_max, "fsm.dac3_max");

      /// SHMIM PARAMETERS ///
      _config(width, "shmimMonitor.width");
      _config(height, "shmimMonitor.height");

      /// COMMAND INPUT PARAMETERS ///
      m_inputType = VOLTAGES;
      _config(m_inputType, "input.type");
      if (!(m_inputType == DACS || m_inputType == VOLTAGES || m_inputType == TTP))
      {
        std::ostringstream oss;
        oss << "Config file sets inputType to a value other than 'dacs', 'voltages', or 'ttp': " << m_inputType;
        log<software_critical>({__FILE__, __LINE__, errno, oss.str()});
        return -1;
      }

      m_inputToggle = SHMIM;
      _config(m_inputToggle, "input.toggle");
      if (!(m_inputToggle == SHMIM || m_inputToggle == INDI))
      {
        std::ostringstream oss;
        oss << "Config file sets m_inputToggle to a value other than 'shmim', or 'indi': " << m_inputToggle;
        log<software_critical>({__FILE__, __LINE__, errno, oss.str()});
        return -1;
      }

      /// ADC STREAM PARAMETERS ///
      m_adcShmimName = configName() + "_adcs";
      _config(m_adcShmimName, "adcStream.shmimName");

      double adcRate = 0;
      _config(adcRate, "adcStream.rate");
      if (!adcRateValid(adcRate))
      {
        std::ostringstream oss;
        oss << "adcStream.rate " << adcRate << " is invalid (must be 0 to " << ADC_MAX_RATE << " Hz). ADC stream is off.";
        log<software_warning>({__FILE__, __LINE__, errno, oss.str()});
        adcRate = 0;
      }
      m_adcStreamRate = adcRate;

      /// FSM CONFIGURATION REGISTER PARAMETERS ///
      for (ConfigField *f : m_configFields)
      {
        int value = -1;
        _config(value, "fsm." + f->name);
        if (value == -1) // not set
        {
          continue;
        }

        if (value < f->min || value > f->max)
        {
          std::ostringstream oss;
          oss << "fsm." << f->name << " " << value << " is invalid (must be " << f->min << " to " << f->max << "). Leaving the fsm's setting unchanged.";
          log<software_warning>({__FILE__, __LINE__, errno, oss.str()});
          continue;
        }

        f->configValue = value;
      }

      return 0;
    }

    void fsmCtrl::loadConfig()
    {
      if (loadConfigImpl(config) < 0)
      {
        log<text_log>("Error during config", logPrio::LOG_CRITICAL);
        m_shutdown = true;
      }

      if (dev::summerDevice<fsmCtrl>::loadConfig(config) < 0)
      {
        log<text_log>("Error during summerDevice config", logPrio::LOG_CRITICAL);
        m_shutdown = true;
      }

      if (telemeterT::loadConfig(config) < 0)
      {
        log<text_log>("Error during telemeter config", logPrio::LOG_CRITICAL);
        m_shutdown = true;
      }

      if (shmimMonitor::loadConfig(config) < 0)
      {
        log<text_log>("Error during telemeter config", logPrio::LOG_CRITICAL);
        m_shutdown = true;
      }

    }

    int fsmCtrl::appStartup()
    {
      if (telemeterT::appStartup() < 0)
      {
        return log<software_error, -1>({__FILE__, __LINE__});
      }

      if (shmimMonitor::appStartup() < 0)
      {
        return log<software_error, -1>({__FILE__, __LINE__});
      }

      if (dev::summerDevice<fsmCtrl>::appStartup() < 0)
      {
        return log<software_error, -1>({__FILE__, __LINE__});
      }

      // set up the  INDI properties
      // dac boundaries
      REG_INDI_NEWPROP(m_indiP_dac1, "dac_1", pcf::IndiProperty::Number);
      m_indiP_dac1.add(pcf::IndiElement("min"));
      m_indiP_dac1.add(pcf::IndiElement("max"));
      m_indiP_dac1["min"] = m_dac1_min;
      m_indiP_dac1["max"] = m_dac1_max;
      REG_INDI_NEWPROP(m_indiP_dac2, "dac_2", pcf::IndiProperty::Number);
      m_indiP_dac2.add(pcf::IndiElement("min"));
      m_indiP_dac2.add(pcf::IndiElement("max"));
      m_indiP_dac2["min"] = m_dac2_min;
      m_indiP_dac2["max"] = m_dac2_max;
      REG_INDI_NEWPROP(m_indiP_dac3, "dac_3", pcf::IndiProperty::Number);
      m_indiP_dac3.add(pcf::IndiElement("min"));
      m_indiP_dac3.add(pcf::IndiElement("max"));
      m_indiP_dac3["min"] = m_dac3_min;
      m_indiP_dac3["max"] = m_dac3_max;

      // vals
      REG_INDI_NEWPROP(m_indiP_val1, "val_1", pcf::IndiProperty::Number);
      m_indiP_val1.add(pcf::IndiElement("current"));
      m_indiP_val1.add(pcf::IndiElement("target"));
      m_indiP_val1["current"] = -99999;
      m_indiP_val1["target"] = -99999;
      REG_INDI_NEWPROP(m_indiP_val2, "val_2", pcf::IndiProperty::Number);
      m_indiP_val2.add(pcf::IndiElement("current"));
      m_indiP_val2.add(pcf::IndiElement("target"));
      m_indiP_val2["current"] = -99999;
      m_indiP_val2["target"] = -99999;
      REG_INDI_NEWPROP(m_indiP_val3, "val_3", pcf::IndiProperty::Number);
      m_indiP_val3.add(pcf::IndiElement("current"));
      m_indiP_val3.add(pcf::IndiElement("target"));
      m_indiP_val3["current"] = -99999;
      m_indiP_val3["target"] = -99999;

      // adcs
      REG_INDI_NEWPROP_NOCB(m_indiP_adc1, "adc_1", pcf::IndiProperty::Number);
      m_indiP_adc1.add(pcf::IndiElement("current"));
      m_indiP_adc1["current"] = -99999;
      REG_INDI_NEWPROP_NOCB(m_indiP_adc2, "adc_2", pcf::IndiProperty::Number);
      m_indiP_adc2.add(pcf::IndiElement("current"));
      m_indiP_adc2["current"] = -99999;
      REG_INDI_NEWPROP_NOCB(m_indiP_adc3, "adc_3", pcf::IndiProperty::Number);
      m_indiP_adc3.add(pcf::IndiElement("current"));
      m_indiP_adc3["current"] = -99999;

      // conversion_factors
      REG_INDI_NEWPROP(m_indiP_conversion_factors, "conversion_factors", pcf::IndiProperty::Number);
      m_indiP_conversion_factors.add(pcf::IndiElement("B"));
      m_indiP_conversion_factors["B"] = m_B;
      m_indiP_conversion_factors.add(pcf::IndiElement("L"));
      m_indiP_conversion_factors["L"] = m_L;
      m_indiP_conversion_factors.add(pcf::IndiElement("v"));
      m_indiP_conversion_factors["v"] = m_v;
      m_indiP_conversion_factors.add(pcf::IndiElement("voltage_max"));
      m_indiP_conversion_factors["voltage_max"] = m_voltage_max;
      m_indiP_conversion_factors.add(pcf::IndiElement("stroke_max"));
      m_indiP_conversion_factors["stroke_max"] = m_stroke_max;

      // input
      REG_INDI_NEWPROP(m_indiP_input, "input", pcf::IndiProperty::Text);
      m_indiP_input.add(pcf::IndiElement("toggle"));
      m_indiP_input["toggle"] = m_inputToggle;
      m_indiP_input.add(pcf::IndiElement("type"));
      m_indiP_input["type"] = m_inputType;

      // type of query
      REG_INDI_NEWPROP(m_indiP_query, "telemetry", pcf::IndiProperty::Text);
      m_indiP_query.add(pcf::IndiElement("query"));
      m_indiP_query["query"] = "none";

      if(!streamExists()) {
        if (createStream() < 0) {
          log<software_error>({__FILE__, __LINE__});
          return -1;
        }
      }

      // Create the ADC shmim
      if (createAdcStream() < 0)
      {
        return log<software_error, -1>({__FILE__, __LINE__, "error creating ADC stream"});
      }

      createStandardIndiNumber<double>(m_indiP_adcStreamRate, "adc_stream_rate", 0.0, ADC_MAX_RATE, 0.0, "%g");
      m_indiP_adcStreamRate["current"] = m_adcStreamRate.load();
      m_indiP_adcStreamRate["target"] = m_adcStreamRate.load();
      if (registerIndiPropertyNew(m_indiP_adcStreamRate, INDI_NEWCALLBACK(m_indiP_adcStreamRate)) < 0)
      {
        return log<software_error, -1>({__FILE__, __LINE__, "failed to register adc_stream_rate"});
      }

      registerIndiPropertyReadOnly(m_indiP_adcStreamName, "adc_stream", pcf::IndiProperty::Text, pcf::IndiProperty::ReadOnly, pcf::IndiProperty::Idle);
      m_indiP_adcStreamName.add(pcf::IndiElement("name"));
      m_indiP_adcStreamName["name"] = m_adcStreamAvailable ? m_adcShmimName : std::string("");

      // Configuration register settings; values are read from the fsm on connect
      if (registerConfigFieldIndi(m_adcClkDivider, INDI_NEWCALLBACK(m_indiP_adcClkDivider)) < 0 ||
          registerConfigFieldIndi(m_adcSamplesToAverage, INDI_NEWCALLBACK(m_indiP_adcSamplesToAverage)) < 0 ||
          registerConfigFieldIndi(m_adcMaxAccums, INDI_NEWCALLBACK(m_indiP_adcMaxAccums)) < 0 ||
          registerConfigFieldIndi(m_chop, INDI_NEWCALLBACK(m_indiP_chop)) < 0)
      {
        return log<software_error, -1>({__FILE__, __LINE__});
      }

      // Hardware control register bits, read-only, -1 until read from fsm
      registerIndiPropertyReadOnly(m_indiP_hwStatus, "hw_status", pcf::IndiProperty::Number, pcf::IndiProperty::ReadOnly, pcf::IndiProperty::Idle);
      for (const HardwareControlBit &b : HardwareControlBits)
      {
        m_indiP_hwStatus.add(pcf::IndiElement(b.name));
        m_indiP_hwStatus[b.name] = -1;
      }

      // Start ADC thread
      if (threadStart(m_adcThread, m_adcThreadInit, m_adcThreadID, m_adcThreadProp, 0, "", "adcStream", this, adcThreadStart) < 0)
      {
        return log<software_error, -1>({__FILE__, __LINE__, "error starting ADC thread"});
      }

      return 0;
    }

    int fsmCtrl::appLogic()
    {
      if (shmimMonitor::appLogic() < 0)
      {
        return log<software_error, -1>({__FILE__, __LINE__});
      }

      // Check that the ADC thread is still running
      XWCAPP_THREAD_CHECK(m_adcThread, adcStream);

      // Set the INDI name, width & heigh properties to those of the shmim
      if (shmimMonitor::updateINDI() < 0)
      {
        log<software_error>({__FILE__, __LINE__});
      }

      if (state() == stateCodes::POWERON)
      {
        if (!powerOnWaitElapsed())
        {
          return 0;
        }
        state(stateCodes::NOTCONNECTED);
      }

      if (state() == stateCodes::NOTCONNECTED)
      {
        int rv;
        // if (type == "serial_port")
        // {
        //   rv = serialPortConnect();
        // }
        // else if (type == "socket")
        // {
        //   rv = socketConnect();
        // }
        rv = dev::summerDevice<fsmCtrl>::connect();

        if (rv == 0)
        {
          state(stateCodes::CONNECTED);
        }
      }

      if (state() == stateCodes::CONNECTED)
      {
        // // Get current adc values
        lockedQuery(adcsQuery);

        // // Get current dac values
        lockedQuery(dacsQuery);

        // Get telemetry
        // queryTelemetry();

        // Apply configured A/D settings
        initConfigFields();

        if (m_inputToggle == SHMIM)
        {
          state(stateCodes::OPERATING);
        }
        if (m_inputToggle == INDI)
        {
          state(stateCodes::READY);
        }

        receive();
      }

      if ((state() == stateCodes::OPERATING) || (state() == stateCodes::READY))
      {
        if (telemeterT::appLogic() < 0)
        {
          log<software_error>({__FILE__, __LINE__});
          return 0;
        }
      }

      return 0;
    }

    int fsmCtrl::appShutdown()
    {
      telemeterT::appShutdown();
      shmimMonitor<fsmCtrl>::appShutdown();
      dev::summerDevice<fsmCtrl>::appShutdown();

      // Stop the ADC thread before destroying the stream it writes
      XWCAPP_THREAD_STOP(m_adcThread);

      if (m_adcImageOpen)
      {
        ImageStreamIO_destroyIm(&m_adcImage);
        m_adcImageOpen = false;
      }

      return 0;
    }

    // //////////////
    // // CONNECTION
    // //////////////

    const std::vector<dev::sdevQuery*>& fsmCtrl::getQueries() const {
      return customQueries;
    }

    void fsmCtrl::receive() {
      lockedRawReceive();

      // Once packet had been received, make sure updates are propagated.
      // Since we don't know the packet type, update all.
      // These update INDI, so they run after the serial lock is released.
      receiveAdcs();
      receiveDacs();
    }

    void fsmCtrl::lockedQuery(dev::sdevQuery *query, bool logIt)
    {
      std::lock_guard<std::mutex> lock(m_serialMutex);

      if (logIt)
      {
        dev::summerDevice<fsmCtrl>::query(query);
      }
      else
      {
        // Same as summerDevice::query but doesn't log each call
        UartParser->TxBinaryPacket(query->getPayloadType(), query->getPayloadData(), query->getPayloadLen());
      }
    }

    void fsmCtrl::lockedRawReceive()
    {
      std::lock_guard<std::mutex> lock(m_serialMutex);
      dev::summerDevice<fsmCtrl>::receive();
      reportInvalidPackets();
    }

    void fsmCtrl::reportInvalidPackets()
    {
      uint64_t count = PacketCallbacks.InvalidPacketCount.load();
      if (count == m_invalidPacketsLogged)
      {
        return;
      }

      auto now = std::chrono::steady_clock::now();
      if (m_invalidPacketsLogged > 0 && std::chrono::duration<double>(now - m_invalidPacketLogTime).count() < INVALID_PACKET_LOG_INTERVAL)
      {
        return;
      }

      log<software_warning>({__FILE__, __LINE__, "rejected " + std::to_string(count - m_invalidPacketsLogged) + " invalid packet(s) from the fsm (bad CRC, length or framing)"});

      m_invalidPacketsLogged = count;
      m_invalidPacketLogTime = now;
    }

    int fsmCtrl::waitForReply(const std::atomic<uint64_t> &counter, uint64_t startCount, double timeout)
    {
      auto deadline = std::chrono::steady_clock::now() + std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(timeout));

      while (true)
      {
        lockedRawReceive();

        if (counter.load() != startCount)
        {
          return 0;
        }

        if (m_shutdown)
        {
          return -1;
        }

        if (std::chrono::steady_clock::now() > deadline)
        {
          return 1;
        }

        std::this_thread::sleep_for(std::chrono::microseconds(150));
      }
    }

    //////////////
    // FSM QUERIES
    //////////////

    // Function to request fsm ADCs
    void fsmCtrl::receiveAdcs()
    {
      AdcsQuery *castAdcsQuery = dynamic_cast<AdcsQuery *>(adcsQuery);

      double samples1 = static_cast<double>(castAdcsQuery->AdcVals[0].Sum());
      double samples2 = static_cast<double>(castAdcsQuery->AdcVals[1].Sum());
      double samples3 = static_cast<double>(castAdcsQuery->AdcVals[2].Sum());

      double numAccums1 = static_cast<double>(castAdcsQuery->AdcVals[0].NumAccums);
      double numAccums2 = static_cast<double>(castAdcsQuery->AdcVals[1].NumAccums);
      double numAccums3 = static_cast<double>(castAdcsQuery->AdcVals[2].NumAccums);

      m_adc1 = (8.192 * ((samples1 - 0) / numAccums1)) / 16777216.0;
      m_adc2 = (8.192 * ((samples2 - 0) / numAccums2)) / 16777216.0;
      m_adc3 = (8.192 * ((samples3 - 0) / numAccums3)) / 16777216.0;

      updateIfChanged(m_indiP_adc1, "current", m_adc1);
      updateIfChanged(m_indiP_adc2, "current", m_adc2);
      updateIfChanged(m_indiP_adc3, "current", m_adc3);
    }

    // Function to request fsm DACs
    void fsmCtrl::receiveDacs()
    {
      DacsQuery *castDacsQuery = dynamic_cast<DacsQuery *>(dacsQuery);

      m_dac1 = static_cast<float>(castDacsQuery->DacSetpoints[0]);
      m_dac2 = static_cast<float>(castDacsQuery->DacSetpoints[1]);
      m_dac3 = static_cast<float>(castDacsQuery->DacSetpoints[2]);

      updateINDICurrentParams();
    }

    // // Function to request fsm telemetry
    // void fsmCtrl::receiveTelemetry()
    // {
    //   TelemetryQuery *castTelemetryQuery = dynamic_cast<TelemetryQuery *>(telemetryQuery);
    // }

    // Function to set fsm DACs
    int fsmCtrl::setDacs(uint32_t *Setpoints)
    {
      if (Setpoints[0] < m_dac1_min || Setpoints[0] > m_dac1_max)
      {
        std::ostringstream oss;
        oss << "Requested dac1 out of range; (min|dac1|max) : (" << m_dac1_min << "|" << Setpoints[0] << "|" << m_dac1_max << ");";
        log<text_log>(oss.str(), logPrio::LOG_ERROR);
        return -1;
      }

      if (Setpoints[1] < m_dac2_min || Setpoints[1] > m_dac2_max)
      {
        std::ostringstream oss;
        oss << "Requested dac2 out of range; (min|dac2|max) : (" << m_dac2_min << "|" << Setpoints[1] << "|" << m_dac2_max << ");";
        log<text_log>(oss.str(), logPrio::LOG_ERROR);
        return -1;
      }

      if (Setpoints[2] < m_dac3_min || Setpoints[2] > m_dac3_max)
      {
        std::ostringstream oss;
        oss << "Requested dac3 out of range; (min|dac3|max) : (" << m_dac3_min << "|" << Setpoints[2] << "|" << m_dac3_max << ");";
        log<text_log>(oss.str(), logPrio::LOG_ERROR);
        return -1;
      }

      std::ostringstream oss;
      oss << "SETDACS: " << Setpoints[0] << " | " << Setpoints[1] << " | " << Setpoints[2];
      log<text_log>(oss.str());

      DacsQuery *castDacsQuery = dynamic_cast<DacsQuery *>(dacsQuery);

      { // Hold payload under the lock because DacsQuery::processReply reads it
        std::lock_guard<std::mutex> lock(m_serialMutex);

        castDacsQuery->setPayload(Setpoints, 3 * sizeof(uint32_t));
        dev::summerDevice<fsmCtrl>::query(castDacsQuery);

        // castDacsQuery->logReply();
        castDacsQuery->resetPayload();
      }

      // Record the commanded values.
      m_dac1 = Setpoints[0];
      m_dac2 = Setpoints[1];
      m_dac3 = Setpoints[2];

      // dev::summerDevice<fsmCtrl>::query(dacsQuery);
      // dev::summerDevice<fsmCtrl>::query(adcsQuery);
      return 0;
    }

    int fsmCtrl::setDacsFromIndi(uint32_t *dacs)
    {
      int rv = setDacs(dacs);
      if (rv == 0)
      {
        updateINDICurrentParams();
      }
      return rv;
    }

    /////////////////////////
    // TELEMETER INTERFACE
    /////////////////////////

    int fsmCtrl::checkRecordTimes()
    {
      return telemeterT::checkRecordTimes(telem_fsm());
    }

    int fsmCtrl::recordTelem(const telem_fsm *)
    {
      lockedQuery(telemetryQuery);

      lockedRawReceive();
      telemetryQuery->logReply();

      // Refresh the hardware control register bits too
      // TODO: add them as actual telemetry logs (requires libMagAOX update)
      refreshHwStatus();

      return recordFsm(true);
    }

    int fsmCtrl::recordFsm(bool force)
    {
      static CGraphFSMTelemetryPayload LastTelemetry; ///< Structure holding the previous fsm voltage measurement.
      TelemetryQuery *telemetryQueryPtr = dynamic_cast<TelemetryQuery *>(telemetryQuery);

      CGraphFSMTelemetryPayload currTelemetry;
      { // The telemetry reply may be processed by any thread
        std::lock_guard<std::mutex> lock(m_serialMutex);
        currTelemetry = telemetryQueryPtr->Telemetry;
      }

      if (!(LastTelemetry == currTelemetry) || force)
      {
        LastTelemetry = currTelemetry;
        telem<telem_fsm>({LastTelemetry.P1V2, LastTelemetry.P2V2, LastTelemetry.P28V, LastTelemetry.P2V5, LastTelemetry.P3V3A, LastTelemetry.P6V, LastTelemetry.P5V, LastTelemetry.P3V3D, LastTelemetry.P4V3, LastTelemetry.N5V, LastTelemetry.N6V, LastTelemetry.P150V});
      }

      return 0;
    }

    /////////////////////////
    // SHMIMMONITOR INTERFACE
    /////////////////////////

    int fsmCtrl::allocate(const dev::shmimT &sp)
    {
      static_cast<void>(sp); // be unused

      // validateStream will delete & recreate stream if it doesn't match size & kw requirements
      if (streamExists()) {
        if (validateStream() < 0) {
          log<software_error>({__FILE__, __LINE__});
          return -1;
        }
      }   

      return 0;
    }

    int fsmCtrl::processImage(void *curr_src,
                              const dev::shmimT &sp)
    {
      static_cast<void>(sp); // be unused

      int rv = commandFSM(curr_src);

      if (rv < 0)
      {
        log<software_critical>({__FILE__, __LINE__, errno, rv, "Error from commandFSM"});
        return rv;
      }

      return rv;
    }

    int fsmCtrl::commandFSM(void *curr_src)
    {
      uint32_t dacs[3] = {0, 0, 0};

      //  if(state() != stateCodes::OPERATING) return 0;
      float val1, val2, val3;
      val1 = ((float *)curr_src)[0];
      val2 = ((float *)curr_src)[1];
      
      if (m_inputType == TTP) {
        val3 = d_piston;
      } else {
        val3 = ((float *)curr_src)[2];
      }

      updateIfChanged(m_indiP_val1, "target", val1);
      updateIfChanged(m_indiP_val2, "target", val2);
      updateIfChanged(m_indiP_val3, "target", val3);

      if (m_inputType == DACS)
      {
        dacs[0] = val1;
        dacs[1] = val2;
        dacs[2] = val3;
      }
      else if (m_inputType == VOLTAGES)
      {
        dacs[0] = vi_to_daci(val1, m_v);
        dacs[1] = vi_to_daci(val2, m_v);
        dacs[2] = vi_to_daci(val3, m_v);
      }
      else if (m_inputType == TTP)
      {
        dacs[0] = ttp_to_dac1(val1, d_piston, m_B, D_per_V, m_v);
        dacs[1] = ttp_to_dac2(val1, val2, d_piston, m_B, m_L, D_per_V, m_v);
        dacs[2] = ttp_to_dac3(val1, val2, d_piston, m_B, m_L, D_per_V, m_v);
      }

      std::ostringstream oss;
      oss << "SHMIM dacs callback: " << dacs[0] << " | " << dacs[1] << " | " << dacs[2];
      log<text_log>(oss.str());

      std::unique_lock<std::mutex> lock(m_indiMutex);

      return setDacs(dacs);
    }

    bool fsmCtrl::streamExists() { 
      // Check if ImageStream exists.
      // From shmimMonitor::smThreadExec.
      int SM_fd;
      char SM_fname[200];
      ImageStreamIO_filename(SM_fname, sizeof(SM_fname), m_shmimName.c_str());
      SM_fd = open(SM_fname, O_RDWR);
      if (SM_fd == -1)
      {
          close(SM_fd);
          return false;
      } else {
        return true;
      }
    }

    int fsmCtrl::validateStream() { 
      std::string inputType = "";

      // If it has the wrong shape, destroy it
      if(m_imageStream.md->size[0] != width || m_imageStream.md->size[1] != height)
      {
        std::ostringstream oss;
        oss << "Shmim '" << shmimMonitor::m_shmimName << "' has the wrong shape: width = " << m_width << ", height = " << m_height << ". Destroying it." << std::endl;
        log<software_warning>({__FILE__, __LINE__, errno, oss.str()});

        ImageStreamIO_destroyIm(&m_imageStream);
        if (createStream() < 0) {
          log<software_error>({__FILE__, __LINE__});
          return -1;
        }
        return 0;        
      }

      // Check if shmim has inputType keyword
      int kwn = 0;
      bool kw_found = false;
      while ((m_imageStream.kw[kwn].type != 'N') && (kwn < m_imageStream.md->NBkw))
      {
        // std::string name(m_imageStream.kw[kwn].name);
        // if (name == kw_name)
        if (std::string(m_imageStream.kw[kwn].name) == kw_name)
        {
          kw_found = true;
          inputType = std::string(m_imageStream.kw[kwn].value.valstr);
          if (!(inputType == DACS || inputType == VOLTAGES || inputType == TTP))
          {
            std::ostringstream oss;
            oss << "Shmim '" << shmimMonitor::m_shmimName << "' has an inputType keyword with a value other than 'dacs', 'voltages', or 'ttp': " << inputType;
            log<software_critical>({__FILE__, __LINE__, errno, oss.str()});
            return -1;
          }

          // If keyword exists, it takes precedence
          m_inputType = inputType;
          updateIfChanged(m_indiP_input, "type", m_inputType);
        }
        kwn++;
      }

      if(!kw_found) 
      {
        // // If imageStream doesn't have an inputType keyword, destroy it        
        // std::ostringstream oss;
        // oss << "Shmim '" << shmimMonitor::m_shmimName << "' doesn't have an inputType keyword specifying its data type. Destroying it." << std::endl;
        // log<software_warning>({__FILE__, __LINE__, errno, oss.str()});      

        // ImageStreamIO_destroyIm(&m_imageStream);
        
        // if (createStream() < 0) {
        //   log<software_error>({__FILE__, __LINE__});
        //   return -1;
        // }

        std::ostringstream oss;
        oss << "No inputType keyword found for shmim '" << shmimMonitor::m_shmimName << ". Defaulting to pre-set input type: " << m_inputType << std::endl;
        log<software_warning>({__FILE__, __LINE__, errno, oss.str()});           
      }

      return 0;
    }

    int fsmCtrl::createStream() { 
      uint32_t imsize[3] = {width, height, 0};

      // Not found, create it
      // _DATATYPE_FLOAT = 9
      // MATH_DATA = 2
      ImageStreamIO_createIm_gpu(&m_imageStream, m_shmimName.c_str(), 2, imsize, _DATATYPE_FLOAT, -1, 1, IMAGE_NB_SEMAPHORE, 1, MATH_DATA, 0);

      // Set name of first keyword is 'inputType'
      strncpy(m_imageStream.kw[0].name, kw_name.c_str(), sizeof(m_imageStream.kw[0].name));
      // Ensure null termination
      m_imageStream.kw[0].name[sizeof(m_imageStream.kw[0].name) - 1] = '\0';
      // Set type
      m_imageStream.kw[0].type = 'S';
      // Set keyword value
      strncpy(m_imageStream.kw[0].value.valstr, m_inputType.c_str(), sizeof(m_imageStream.kw[0].value.valstr));
      // Ensure null termination
      m_imageStream.kw[0].value.valstr[sizeof(m_imageStream.kw[0].value.valstr) - 1] = '\0';

      std::ostringstream oss;
      oss << "Created: " << m_shmimName << std::endl;
      log<text_log>(oss.str());

      return 0;
    }

    /////////////////////////
    // ADC STREAM
    /////////////////////////

    bool fsmCtrl::adcRateValid(double rate)
    {
      return std::isfinite(rate) && rate >= 0 && rate <= ADC_MAX_RATE;
    }

    int fsmCtrl::createAdcStream()
    {
      // Same shape as the command shmim
      uint32_t imsize[3] = {static_cast<uint32_t>(width), static_cast<uint32_t>(height), 0};

      if (static_cast<uint64_t>(imsize[0]) * imsize[1] < 3)
      {
        std::ostringstream oss;
        oss << "Command shmim shape " << imsize[0] << "x" << imsize[1] << " has fewer than 3 pixels. ADC stream disabled.";
        log<software_warning>({__FILE__, __LINE__, errno, oss.str()});

        m_adcStreamAvailable = false;
        m_adcStreamRate = 0;
        return 0;
      }

      // Always re-creates the file, so a stale stream with another shape can't survive
      if (ImageStreamIO_createIm_gpu(&m_adcImage, m_adcShmimName.c_str(), 2, imsize, _DATATYPE_FLOAT, -1, 1, IMAGE_NB_SEMAPHORE, 0, MATH_DATA, 0) != IMAGESTREAMIO_SUCCESS)
      {
        return log<software_error, -1>({__FILE__, __LINE__, "failed to create ADC shmim " + m_adcShmimName});
      }

      // Start from all zeros
      for (uint64_t i = 0; i < static_cast<uint64_t>(imsize[0]) * imsize[1]; ++i)
      {
        m_adcImage.array.F[i] = 0;
      }

      m_adcImageOpen = true;
      m_adcStreamAvailable = true;

      log<software_info>({__FILE__, __LINE__, errno, "Created ADC stream: " + m_adcShmimName});

      return 0;
    }

    void fsmCtrl::writeAdcStream(const float *vals, const timespec &sendTime, const timespec &recvTime)
    {
      m_adcImage.md->write = 1;

      // The first 3 pixels hold the ADC values.
      for (int i = 0; i < 3; ++i)
      {
        m_adcImage.array.F[i] = vals[i];
      }

      m_adcImage.md->atime = sendTime;
      m_adcImage.md->writetime = recvTime;
      m_adcImage.md->cnt0++;
      m_adcImage.md->cnt1 = 0;

      m_adcImage.md->write = 0;
      ImageStreamIO_sempost(&m_adcImage, -1);
    }

    double fsmCtrl::adcToVolts(const AdcAccumulator &acc)
    {
      // Same conversion as receiveAdcs (NaN if NumAccums is 0)
      return acc.Volts();
    }

    void fsmCtrl::adcThreadStart(fsmCtrl *f)
    {
      f->adcThreadExec();
    }

    void fsmCtrl::adcThreadExec()
    {
      m_adcThreadID = syscall(SYS_gettid);

      // Wait for the thread starter to finish initializing this thread.
      while (m_adcThreadInit == true && m_shutdown == 0)
      {
        sleep(1);
      }

      using clock = std::chrono::steady_clock;
      const auto idleSlice = std::chrono::milliseconds(20);

      auto nextPoll = clock::now();

      resetAdcStats();

      while (m_shutdown == 0)
      {
        double rate = m_adcStreamRate.load();

        AdcsQuery *castAdcsQuery = dynamic_cast<AdcsQuery *>(adcsQuery);

        if (rate <= 0 || !m_adcStreamAvailable || (state() != stateCodes::OPERATING && state() != stateCodes::READY))
        {
          // When not streaming requests, ADC replies (e.g. from an INDI query) are logged as usual
          castAdcsQuery->m_logReplies = true;

          // Statistics start fresh when streaming restarts.
          resetAdcStats();
          m_adcLastSeenCount = castAdcsQuery->m_replyCount.load();

          std::this_thread::sleep_for(idleSlice);
          nextPoll = clock::now();
          continue;
        }

        // Don't log every ADC reply when streaming
        castAdcsQuery->m_logReplies = false;

        pollAdcs();

        reportAdcStats();

        // If overran, restart from now
        nextPoll += std::chrono::duration_cast<clock::duration>(std::chrono::duration<double>(1.0 / rate));
        if (nextPoll < clock::now())
        {
          nextPoll = clock::now();
          continue;
        }

        // Notice rate changes and shutdown
        while (m_shutdown == 0 && m_adcStreamRate.load() == rate)
        {
          auto now = clock::now();
          if (now >= nextPoll)
          {
            break;
          }
          std::this_thread::sleep_for(std::min<clock::duration>(nextPoll - now, idleSlice));
        }
      }
    }

    void fsmCtrl::resetAdcStats()
    {
      m_adcPolls = 0;
      m_adcOnTime = 0;
      m_adcTimeouts = 0;
      m_adcLate = 0;
      m_adcNewData = 0;
      m_adcNoData = 0;
      m_adcRttMinMs = 0;
      m_adcRttMaxMs = 0;
      m_adcRttSumMs = 0;
      m_adcLateMaxMs = 0;
      m_adcStatsStart = std::chrono::steady_clock::now();
    }

    void fsmCtrl::reportAdcStats()
    {
      double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - m_adcStatsStart).count();
      if (elapsed < 5.0)
      {
        return;
      }

      std::ostringstream oss;
      oss << "ADC stream (last " << std::fixed << std::setprecision(1) << elapsed << " s): " << m_adcPolls << " polls, " << m_adcOnTime << " on time ("
          << m_adcNewData << " new data, " << m_adcNoData << " no new data), " << m_adcTimeouts << " timed out, " << m_adcLate
          << " late replies; achieved " << m_adcNewData / elapsed << " Hz";

      if (m_adcOnTime > 0)
      {
        oss << "; reply time min/mean/max " << std::setprecision(2) << m_adcRttMinMs << "/" << m_adcRttSumMs / m_adcOnTime << "/" << m_adcRttMaxMs << " ms";
      }

      if (m_adcLateMaxMs > 0)
      {
        oss << "; slowest late reply " << std::setprecision(2) << m_adcLateMaxMs << " ms";
      }

      oss << " (timeout " << std::setprecision(0) << ADC_REPLY_TIMEOUT * 1000 << " ms)";

      log<software_debug>({__FILE__, __LINE__, oss.str()});

      resetAdcStats();
    }

    int fsmCtrl::pollAdcs()
    {
      AdcsQuery *castAdcsQuery = dynamic_cast<AdcsQuery *>(adcsQuery);

      using clock = std::chrono::steady_clock;

      // Drain pending input first; count any unexpected reply as late.
      lockedRawReceive();

      uint64_t startCount = castAdcsQuery->m_replyCount.load();
      m_adcLate += startCount - m_adcLastSeenCount;
      m_adcLastSeenCount = startCount;

      timespec sendTime;
      clock_gettime(CLOCK_REALTIME, &sendTime);
      auto sendSteady = clock::now();
      lockedQuery(adcsQuery, false);
      ++m_adcPolls;

      // Wait for the reply; the lock is released between checks
      int rv = waitForReply(castAdcsQuery->m_replyCount, startCount, ADC_REPLY_TIMEOUT);
      if (rv < 0) // shutting down
      {
        return 0;
      }

      if (rv > 0)
      {
        // Skip this frame, then wait up to one more timeout for the late reply and drain it.
        ++m_adcTimeouts;

        if (waitForReply(castAdcsQuery->m_replyCount, startCount, ADC_REPLY_TIMEOUT) == 0)
        {
          double lateMs = std::chrono::duration<double, std::milli>(clock::now() - sendSteady).count();
          if (lateMs > m_adcLateMaxMs)
          {
            m_adcLateMaxMs = lateMs;
          }
        }

        uint64_t settleCount = castAdcsQuery->m_replyCount.load();
        m_adcLate += settleCount - startCount;
        m_adcLastSeenCount = settleCount;

        return 1;
      }

      timespec recvTime;
      clock_gettime(CLOCK_REALTIME, &recvTime);

      double rttMs = std::chrono::duration<double, std::milli>(clock::now() - sendSteady).count();
      if (m_adcOnTime == 0 || rttMs < m_adcRttMinMs)
      {
        m_adcRttMinMs = rttMs;
      }
      if (rttMs > m_adcRttMaxMs)
      {
        m_adcRttMaxMs = rttMs;
      }
      m_adcRttSumMs += rttMs;
      ++m_adcOnTime;

      // More than one reply means an even more delayed one arrived in the same read
      uint64_t count = castAdcsQuery->m_replyCount.load();
      m_adcLate += count - startCount - 1;
      m_adcLastSeenCount = count;

      AdcAccumulator vals[3];
      { // Copy the reply under lock
        std::lock_guard<std::mutex> lock(m_serialMutex);
        std::copy(castAdcsQuery->AdcVals, castAdcsQuery->AdcVals + 3, vals);
      }

      // If no new readings since the last read, count the frame, but don't write it
      if (vals[0].NumAccums == 0 && vals[1].NumAccums == 0 && vals[2].NumAccums == 0)
      {
        ++m_adcNoData;
        return 0;
      }
      ++m_adcNewData;

      float volts[3];
      for (int i = 0; i < 3; ++i)
      {
        volts[i] = static_cast<float>(adcToVolts(vals[i]));
      }

      writeAdcStream(volts, sendTime, recvTime);

      return 0;
    }

    /////////////////////////
    // CONFIGURATION REGISTERS
    /////////////////////////

    int fsmCtrl::configTransaction(ConfigRegisterQuery *query, const uint32_t *writeValue, uint32_t &readback)
    {
      uint64_t startCount = query->m_replyCount.load();

      {
        // The payload is set and reset under the serial lock, as in setDacs
        std::lock_guard<std::mutex> lock(m_serialMutex);

        if (writeValue != nullptr)
        {
          query->setPayload(writeValue, sizeof(uint32_t));
        }
        dev::summerDevice<fsmCtrl>::query(query);
        query->resetPayload();
      }

      if (waitForReply(query->m_replyCount, startCount, CONFIG_REPLY_TIMEOUT) != 0)
      {
        return log<software_error, -1>({__FILE__, __LINE__, "no reply from the fsm to a configuration register request"});
      }

      {
        // Process replies under the serial lock
        std::lock_guard<std::mutex> lock(m_serialMutex);
        readback = query->Value;
      }

      return 0;
    }

    uint16_t fsmCtrl::configFieldValue(const ConfigField &f, uint32_t reg)
    {
      uint32_t mask = (1u << f.width) - 1;
      return static_cast<uint16_t>((reg >> f.shift) & mask);
    }

    uint32_t fsmCtrl::configFieldReplace(const ConfigField &f, uint32_t reg, uint16_t value)
    {
      uint32_t mask = ((1u << f.width) - 1) << f.shift;
      return (reg & ~mask) | ((static_cast<uint32_t>(value) << f.shift) & mask);
    }

    int fsmCtrl::readConfigField(const ConfigField &f, uint16_t &value)
    {
      uint32_t reg;
      if (configTransaction(f.query, nullptr, reg) < 0)
      {
        return log<software_error, -1>({__FILE__, __LINE__, "error reading " + f.name});
      }

      value = configFieldValue(f, reg);
      return 0;
    }

    int fsmCtrl::writeConfigField(const ConfigField &f, uint16_t value, uint16_t &readback)
    {
      // Read the whole register first, so all other bits are written back unchanged
      uint32_t reg;
      if (configTransaction(f.query, nullptr, reg) < 0)
      {
        return log<software_error, -1>({__FILE__, __LINE__, "error reading " + f.name + " before writing it"});
      }

      uint32_t newReg = configFieldReplace(f, reg, value);
      if (configTransaction(f.query, &newReg, reg) < 0)
      {
        return log<software_error, -1>({__FILE__, __LINE__, "error writing " + f.name});
      }

      readback = configFieldValue(f, reg);
      if (readback != value)
      {
        std::ostringstream oss;
        oss << f.name << ": wrote " << value << " but the fsm reports " << readback;
        log<software_warning>({__FILE__, __LINE__, errno, oss.str()});
      }

      return 0;
    }

    void fsmCtrl::initConfigFields()
    {
      for (ConfigField *f : m_configFields)
      {
        uint16_t value;
        int rv;
        if (f->configValue >= 0)
        {
          rv = writeConfigField(*f, static_cast<uint16_t>(f->configValue), value);
        }
        else
        {
          rv = readConfigField(*f, value);
        }

        if (rv < 0)
        {
          continue;
        }

        updateConfigFieldIndi(*f, value);
      }

      // The first read after connecting doesn't report fault changes
      {
        std::lock_guard<std::mutex> lock(m_hwStatusMutex);
        m_hwStatusValid = false;
      }
      refreshHwStatus();
    }

    void fsmCtrl::updateConfigFieldIndi(ConfigField &f, uint16_t value)
    {
      f.currentValue = value;

      if (f.toggle)
      {
        updateSwitchIfChanged(*f.indiP, "toggle", value ? pcf::IndiElement::On : pcf::IndiElement::Off, INDI_IDLE);
      }
      else
      {
        updateIfChanged(*f.indiP, "current", value);
        updateIfChanged(*f.indiP, "target", value);
      }
    }

    int fsmCtrl::registerConfigFieldIndi(ConfigField &f, int (*callback)(void *, const pcf::IndiProperty &))
    {
      if (f.toggle)
      {
        // Off until read from the fsm on connect
        createStandardIndiToggleSw(*f.indiP, f.name);
      }
      else
      {
        createStandardIndiNumber<int>(*f.indiP, f.name, f.min, f.max, 1, "%d");

        // Unknown until read from the fsm on connect
        (*f.indiP)["current"] = -1;
        (*f.indiP)["target"] = -1;
      }

      if (registerIndiPropertyNew(*f.indiP, callback) < 0)
      {
        return log<software_error, -1>({__FILE__, __LINE__, "failed to register " + f.name});
      }

      return 0;
    }

    int fsmCtrl::newCallBack_configField(ConfigField &f, const pcf::IndiProperty &ipRecv)
    {
      // Never takes m_indiMutex while holding m_serialMutex, so holding it here respects the lock order
      std::unique_lock<std::mutex> lock(m_indiMutex);

      int target;
      if (f.toggle)
      {
        if (!ipRecv.find("toggle"))
        {
          return 0;
        }
        target = (ipRecv["toggle"].getSwitchState() == pcf::IndiElement::On) ? 1 : 0;
      }
      else if (indiTargetUpdate(*f.indiP, target, ipRecv, false) < 0)
      {
        return log<software_error, -1>({__FILE__, __LINE__});
      }

      std::ostringstream oss;
      if (state() != stateCodes::OPERATING && state() != stateCodes::READY)
      {
        oss << "Rejected " << f.name << " " << target << ": fsm not connected";
      }
      else if (target < f.min || target > f.max)
      {
        oss << "Rejected " << f.name << " " << target << " (must be " << f.min << " to " << f.max << ")";
      }

      uint16_t readback;
      if (oss.str().empty() && writeConfigField(f, static_cast<uint16_t>(target), readback) < 0)
      {
        oss << "Error writing " << f.name << " " << target;
      }

      if (!oss.str().empty())
      {
        log<software_error>({__FILE__, __LINE__, errno, oss.str()});

        // Put the INDI property back to the value in use
        if (f.currentValue >= 0)
        {
          updateConfigFieldIndi(f, static_cast<uint16_t>(f.currentValue));
        }
        return -1;
      }

      updateConfigFieldIndi(f, readback);

      // Writing the hardware control register can change other status bits too
      if (f.query == hwConfigQuery)
      {
        refreshHwStatus();
      }

      oss << f.name << " set to " << readback;
      log<software_info>({__FILE__, __LINE__, errno, oss.str()});

      return 0;
    }

    int fsmCtrl::refreshHwStatus()
    {
      uint32_t reg;
      if (configTransaction(hwConfigQuery, nullptr, reg) < 0)
      {
        return log<software_error, -1>({__FILE__, __LINE__, "error reading the hardware control register"});
      }

      std::lock_guard<std::mutex> lock(m_hwStatusMutex);

      uint32_t changedFaults = m_hwStatusValid ? ((reg ^ m_hwStatus) & HardwareControlFaultMask) : 0;
      if (changedFaults)
      {
        std::ostringstream oss;
        oss << "fsm fault bits changed:";
        for (const HardwareControlBit &b : HardwareControlBits)
        {
          if (changedFaults & (1u << b.bit))
          {
            oss << " " << b.name << " " << ((m_hwStatus >> b.bit) & 1) << "->" << ((reg >> b.bit) & 1);
          }
        }
        log<software_warning>({__FILE__, __LINE__, errno, oss.str()});
      }

      m_hwStatus = reg;
      m_hwStatusValid = true;

      for (const HardwareControlBit &b : HardwareControlBits)
      {
        updateIfChanged(m_indiP_hwStatus, b.name, static_cast<int>((reg >> b.bit) & 1));
      }

      return 0;
    }

    ////////////////////
    // INDI CALLBACKS
    ////////////////////

    // callback from setting m_indiP_val1
    // only 'target' is editable ('current' should be updated by code)
    INDI_NEWCALLBACK_DEFN(fsmCtrl, m_indiP_val1)
    (const pcf::IndiProperty &ipRecv)
    {
      INDI_VALIDATE_CALLBACK_PROPS(m_indiP_val1, ipRecv);

      float current = -999999, target = -999999;

      if (ipRecv.find("current"))
      {
        current = ipRecv["current"].get<float>();
      }

      if (ipRecv.find("target"))
      {
        target = ipRecv["target"].get<float>();
      }

      if (target == -999999)
        target = current;

      if (target == -999999)
        return 0;

      // Value only settable via INDI if FSM in READY state
      if (state() == stateCodes::READY)
      {
        // Lock the mutex, waiting if necessary
        std::unique_lock<std::mutex> lock(m_indiMutex);

        updateIfChanged(m_indiP_val1, "target", target);

        uint32_t dacs[3] = {0, 0, 0};

        if (m_inputType == DACS)
        {
          dacs[0] = target;
        }
        else if (m_inputType == VOLTAGES)
        {
          dacs[0] = vi_to_daci(target, m_v);
        }
        else if (m_inputType == TTP)
        {
          dacs[0] = ttp_to_dac1(target, d_piston, m_B, D_per_V, m_v);
        }

        dacs[1] = m_dac2;
        dacs[2] = m_dac3;

        std::ostringstream oss;
        oss << "INDI dacs callback: " << dacs[0] << " | " << dacs[1] << " | " << dacs[2];
        log<text_log>(oss.str());

        return setDacsFromIndi(dacs);
      }
      return 0;
    }

    // callback from setting m_indiP_val2
    // only 'target' is editable ('current' should be updated by code)
    INDI_NEWCALLBACK_DEFN(fsmCtrl, m_indiP_val2)
    (const pcf::IndiProperty &ipRecv)
    {
      INDI_VALIDATE_CALLBACK_PROPS(m_indiP_val2, ipRecv);
      float current = -999999, target = -999999;

      if (ipRecv.find("current"))
      {
        current = ipRecv["current"].get<float>();
      }

      if (ipRecv.find("target"))
      {
        target = ipRecv["target"].get<float>();
      }

      if (target == -999999)
        target = current;

      if (target == -999999)
        return 0;

      // Value only settable via INDI if FSM in READY state
      if (state() == stateCodes::READY)
      {
        // Lock the mutex, waiting if necessary
        std::unique_lock<std::mutex> lock(m_indiMutex);

        updateIfChanged(m_indiP_val2, "target", target);

        uint32_t dacs[3] = {0, 0, 0};
        dacs[0] = m_dac1;

        if (m_inputType == DACS)
        {
          dacs[1] = target;
        }
        else if (m_inputType == VOLTAGES)
        {
          dacs[1] = vi_to_daci(target, m_v);
        }
        else if (m_inputType == TTP)
        {
          // Get current alpha and z to calculate dac2 from the target
          double tip = daci_to_tip(m_dac1, m_dac2, m_dac3, m_B, D_per_V, m_v);
          dacs[1] = ttp_to_dac2(tip, target, d_piston, m_B, m_L, D_per_V, m_v);
        }

        dacs[2] = m_dac3;

        std::ostringstream oss;
        oss << "INDI dacs callback: " << dacs[0] << " | " << dacs[1] << " | " << dacs[2];
        log<text_log>(oss.str());

        return setDacsFromIndi(dacs);
      }
      return 0;
    }

    // callback from setting m_indiP_val3
    // only 'target' is editable ('current' should be updated by code)
    INDI_NEWCALLBACK_DEFN(fsmCtrl, m_indiP_val3)
    (const pcf::IndiProperty &ipRecv)
    {
      INDI_VALIDATE_CALLBACK_PROPS(m_indiP_val3, ipRecv);
      float current = -999999, target = -999999;

      if (ipRecv.find("current"))
      {
        current = ipRecv["current"].get<float>();
      }

      if (ipRecv.find("target"))
      {
        target = ipRecv["target"].get<float>();
      }

      if (target == -999999)
        target = current;

      if (target == -999999)
        return 0;

      // Value only settable via INDI if FSM in READY state
      if (state() == stateCodes::READY)
      {
        // Lock the mutex, waiting if necessary
        std::unique_lock<std::mutex> lock(m_indiMutex);

        updateIfChanged(m_indiP_val3, "target", target);

        uint32_t dacs[3] = {0, 0, 0};
        dacs[0] = m_dac1;
        dacs[1] = m_dac2;

        if (m_inputType == DACS)
        {
          dacs[2] = target;
        }
        else if (m_inputType == VOLTAGES)
        {
          dacs[2] = vi_to_daci(target, m_v);
        }
        else if (m_inputType == TTP)
        {
          // Get current tip and beta to calculate dac3 from the target
          double tip = daci_to_tip(m_dac1, m_dac2, m_dac3, m_B, D_per_V, m_v);
          double tilt = daci_to_tilt(m_dac2, m_dac3, m_L, D_per_V, m_v);
          dacs[2] = ttp_to_dac3(tip, tilt, target, m_B, m_L, D_per_V, m_v);
        }

        std::ostringstream oss;
        oss << "INDI dacs callback: " << dacs[0] << " | " << dacs[1] << " | " << dacs[2];
        log<text_log>(oss.str());

        return setDacsFromIndi(dacs);
      }
      return 0;
    }

    // callback from setting conversion_factors
    INDI_NEWCALLBACK_DEFN(fsmCtrl, m_indiP_conversion_factors)
    (const pcf::IndiProperty &ipRecv)
    {
      INDI_VALIDATE_CALLBACK_PROPS(m_indiP_conversion_factors, ipRecv);
      if (ipRecv.find("B"))
      {
        m_B = ipRecv["B"].get<float>();
        updateIfChanged(m_indiP_conversion_factors, "B", m_B);
      }

      if (ipRecv.find("L"))
      {
        m_L = ipRecv["L"].get<float>();
        updateIfChanged(m_indiP_conversion_factors, "L", m_L);
      }

      if (ipRecv.find("v"))
      {
        m_v = ipRecv["v"].get<float>();
        updateIfChanged(m_indiP_conversion_factors, "v", m_v);
      }

      if (ipRecv.find("voltage_max"))
      {
        m_v = ipRecv["voltage_max"].get<float>();
        updateIfChanged(m_indiP_conversion_factors, "voltage_max", m_voltage_max);
      }

      if (ipRecv.find("stroke_max"))
      {
        m_v = ipRecv["stroke_max"].get<float>();
        updateIfChanged(m_indiP_conversion_factors, "stroke_max", m_stroke_max);
      }

      std::ostringstream oss;
      oss << "INDI conversion_factors callback: " << m_B << " | " << m_L << " | " << m_v << " | " << m_voltage_max << " | " << m_stroke_max;
      log<text_log>(oss.str());
      return 0;
    }

    // callback from setting m_indiP_input (dacs, voltages, ttp)
    INDI_NEWCALLBACK_DEFN(fsmCtrl, m_indiP_input)
    (const pcf::IndiProperty &ipRecv)
    {
      INDI_VALIDATE_CALLBACK_PROPS(m_indiP_input, ipRecv);
      if (ipRecv.find("type"))
      {
        std::string type = ipRecv["type"].get<std::string>();
        if (!(type == DACS || type == VOLTAGES || type == TTP))
        {
          std::ostringstream oss;
          oss << "input.type '" << type << "' not dacs, voltages or ttp";
          log<software_critical>({__FILE__, __LINE__, errno, oss.str()});
          return -1;
        }

        m_inputType = type;
        updateIfChanged(m_indiP_input, "type", m_inputType);

        if (state() == stateCodes::READY)
        {
          // Reset target values
          updateIfChanged(m_indiP_val1, "target", -99999);
          updateIfChanged(m_indiP_val2, "target", -99999);
          updateIfChanged(m_indiP_val3, "target", -99999);
          // Update current values
          updateINDICurrentParams();
        }

        std::ostringstream oss;
        oss << "INDI input type callback: " << m_inputType;
        log<text_log>(oss.str());
      }

      if (ipRecv.find("toggle"))
      {
        std::string toggle = ipRecv["toggle"].get<std::string>();
        if (toggle == SHMIM)
        {
          state(stateCodes::OPERATING);
          updateIfChanged(m_indiP_input, "toggle", toggle);
        }
        if (toggle == INDI)
        {
          state(stateCodes::READY);
          updateIfChanged(m_indiP_input, "toggle", toggle);

          {
            // Start INDI from the last values commanded
            std::lock_guard<std::mutex> lock(m_indiMutex);
            updateINDICurrentParams();
          }
        }

        std::ostringstream oss;
        oss << "INDI input toggle: " << m_inputToggle;
        log<text_log>(oss.str());
      }
      return 0;
    }

    // callback from setting m_indiP_dac1 (min, max)
    INDI_NEWCALLBACK_DEFN(fsmCtrl, m_indiP_dac1)
    (const pcf::IndiProperty &ipRecv)
    {
      INDI_VALIDATE_CALLBACK_PROPS(m_indiP_dac1, ipRecv);

      std::ostringstream oss;

      if (ipRecv.find("min"))
      {
        m_dac1_min = ipRecv["min"].get<uint32_t>();
        oss << "INDI dac1 min callback: " << m_dac1_min;
        updateIfChanged(m_indiP_dac1, "min", m_dac1_min);
      }

      if (ipRecv.find("max"))
      {
        m_dac1_max = ipRecv["max"].get<uint32_t>();
        oss << "INDI dac1 max callback: " << m_dac1_max;
        updateIfChanged(m_indiP_dac1, "max", m_dac1_max);
      }

      log<text_log>(oss.str());
      return 0;
    }

    // callback from setting m_indiP_dac2 (min, max)
    INDI_NEWCALLBACK_DEFN(fsmCtrl, m_indiP_dac2)
    (const pcf::IndiProperty &ipRecv)
    {
      INDI_VALIDATE_CALLBACK_PROPS(m_indiP_dac2, ipRecv);

      std::ostringstream oss;

      if (ipRecv.find("min"))
      {
        m_dac2_min = ipRecv["min"].get<uint32_t>();
        oss << "INDI dac2 min callback: " << m_dac2_min;
        updateIfChanged(m_indiP_dac2, "min", m_dac2_min);
      }

      if (ipRecv.find("max"))
      {
        m_dac2_max = ipRecv["max"].get<uint32_t>();
        oss << "INDI dac2 max callback: " << m_dac2_max;
        updateIfChanged(m_indiP_dac2, "max", m_dac2_max);
      }

      log<text_log>(oss.str());
      return 0;
    }

    // callback from setting m_indiP_dac3 (min, max)
    INDI_NEWCALLBACK_DEFN(fsmCtrl, m_indiP_dac3)
    (const pcf::IndiProperty &ipRecv)
    {
      INDI_VALIDATE_CALLBACK_PROPS(m_indiP_dac3, ipRecv);

      std::ostringstream oss;

      if (ipRecv.find("min"))
      {
        m_dac3_min = ipRecv["min"].get<uint32_t>();
        oss << "INDI dac3 min callback: " << m_dac3_min;
        updateIfChanged(m_indiP_dac3, "min", m_dac3_min);
      }

      if (ipRecv.find("max"))
      {
        m_dac3_max = ipRecv["max"].get<uint32_t>();
        oss << "INDI dac3 max callback: " << m_dac3_max;
        updateIfChanged(m_indiP_dac3, "max", m_dac3_max);
      }

      log<text_log>(oss.str());
      return 0;
    }

    // // callback from setting m_indiP_adc1 - not a settable param
    // INDI_NEWCALLBACK_DEFN(fsmCtrl, m_indiP_adc1)
    // (const pcf::IndiProperty &ipRecv)
    // {
    //   log<text_log>("INDI callback.");
    //   return 0;
    // }

    // // callback from setting m_indiP_adc2 - not a settable param
    // INDI_NEWCALLBACK_DEFN(fsmCtrl, m_indiP_adc2)
    // (const pcf::IndiProperty &ipRecv)
    // {
    //   log<text_log>("INDI callback.");
    //   return 0;
    // }

    // // callback from setting m_indiP_adc3 - not a settable param
    // INDI_NEWCALLBACK_DEFN(fsmCtrl, m_indiP_adc3)
    // (const pcf::IndiProperty &ipRecv)
    // {
    //   log<text_log>("INDI callback.");
    //   return 0;
    // }

    // callback from setting m_indiP_query - trigger adc or dac query
    INDI_NEWCALLBACK_DEFN(fsmCtrl, m_indiP_query)
    (const pcf::IndiProperty &ipRecv)
    {
      INDI_VALIDATE_CALLBACK_PROPS(m_indiP_query, ipRecv);

      if (ipRecv.find("query"))
      {
        std::string query_obj = ipRecv["query"].get<std::string>();
        if (query_obj == "adc")
        {
          log<text_log>("INDI query ADCs.");
          lockedQuery(adcsQuery);
          updateIfChanged(m_indiP_query, "query", "adc");
        }
        else if (query_obj == "dac")
        {
          log<text_log>("INDI query ADCs.");
          lockedQuery(dacsQuery);
          updateIfChanged(m_indiP_query, "query", "dac");
        }
        else
        {
          log<text_log>("INDI query of unknown.");
          updateIfChanged(m_indiP_query, "query", "none");
        }
      }
      return 0;
    }

    // callback from setting m_indiP_adcStreamRate - set the ADC stream rate
    INDI_NEWCALLBACK_DEFN(fsmCtrl, m_indiP_adcStreamRate)
    (const pcf::IndiProperty &ipRecv)
    {
      INDI_VALIDATE_CALLBACK_PROPS(m_indiP_adcStreamRate, ipRecv);

      std::unique_lock<std::mutex> lock(m_indiMutex);

      double target;
      if (indiTargetUpdate(m_indiP_adcStreamRate, target, ipRecv, false) < 0)
      {
        return log<software_error, -1>({__FILE__, __LINE__});
      }

      if (!adcRateValid(target) || (target > 0 && !m_adcStreamAvailable))
      {
        std::ostringstream oss;
        if (!m_adcStreamAvailable)
        {
          oss << "Rejected adc_stream_rate " << target << ": ADC stream is disabled (command shmim has fewer than 3 pixels)";
        }
        else
        {
          oss << "Rejected adc_stream_rate " << target << " (must be 0 to " << ADC_MAX_RATE << " Hz)";
        }
        log<software_error>({__FILE__, __LINE__, errno, oss.str()});

        // Set the target to the rate being used
        updateIfChanged(m_indiP_adcStreamRate, "target", m_adcStreamRate.load());
        return -1;
      }

      m_adcStreamRate = target;

      updateIfChanged(m_indiP_adcStreamRate, "current", target);
      updateIfChanged(m_indiP_adcStreamRate, "target", target);

      std::ostringstream oss;
      oss << "ADC stream rate set to " << target << " Hz";
      log<software_info>({__FILE__, __LINE__, errno, oss.str()});

      return 0;
    }

    // callback from setting m_indiP_adcClkDivider - set the A/D clock divider
    INDI_NEWCALLBACK_DEFN(fsmCtrl, m_indiP_adcClkDivider)
    (const pcf::IndiProperty &ipRecv)
    {
      INDI_VALIDATE_CALLBACK_PROPS(m_indiP_adcClkDivider, ipRecv);
      return newCallBack_configField(m_adcClkDivider, ipRecv);
    }

    // callback from setting m_indiP_adcSamplesToAverage - set the A/D samples averaged per result
    INDI_NEWCALLBACK_DEFN(fsmCtrl, m_indiP_adcSamplesToAverage)
    (const pcf::IndiProperty &ipRecv)
    {
      INDI_VALIDATE_CALLBACK_PROPS(m_indiP_adcSamplesToAverage, ipRecv);
      return newCallBack_configField(m_adcSamplesToAverage, ipRecv);
    }

    // callback from setting m_indiP_adcMaxAccums - set the max A/D results accumulated between reads
    INDI_NEWCALLBACK_DEFN(fsmCtrl, m_indiP_adcMaxAccums)
    (const pcf::IndiProperty &ipRecv)
    {
      INDI_VALIDATE_CALLBACK_PROPS(m_indiP_adcMaxAccums, ipRecv);
      return newCallBack_configField(m_adcMaxAccums, ipRecv);
    }

    // callback from setting m_indiP_chop - turn A/D chopping on or off
    INDI_NEWCALLBACK_DEFN(fsmCtrl, m_indiP_chop)
    (const pcf::IndiProperty &ipRecv)
    {
      INDI_VALIDATE_CALLBACK_PROPS(m_indiP_chop, ipRecv);
      return newCallBack_configField(m_chop, ipRecv);
    }

    /////////
    // UTILS
    /////////

    void fsmCtrl::updateINDICurrentParams()
    {
      float val1, val2, val3;

      if (m_inputType == DACS)
      {
        val1 = m_dac1;
        val2 = m_dac2;
        val3 = m_dac3;
      }
      else if (m_inputType == VOLTAGES)
      {
        val1 = daci_to_vi(m_dac1, m_v);
        val2 = daci_to_vi(m_dac2, m_v);
        val3 = daci_to_vi(m_dac3, m_v);
      }
      else if (m_inputType == TTP)
      {
        val1 = daci_to_tip(m_dac1, m_dac2, m_dac3, m_B, D_per_V, m_v);
        val2 = daci_to_tilt(m_dac2, m_dac3, m_L, D_per_V, m_v);
        val3 = d_piston;
      }

      updateIfChanged(m_indiP_val1, "current", val1);
      updateIfChanged(m_indiP_val2, "current", val2);
      updateIfChanged(m_indiP_val3, "current", val3);
    }

  } // namespace app
} // namespace MagAOX