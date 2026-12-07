# Step 1 tests for get/set_servo_data (#160)

Context: the code is done (encode_get_servo_data, encode_set_servo_data, the CommandIds and
test_types). Only the tests are written here. If a test finds a code problem, stop and discuss it;
don't fix the code. The main plan is /ws/plan_del/i-need-to-implement-dreamy-marble.md.

## test/test_encode.cpp: replace the two EncodeServoData tests
- GetServoDataFrame: get(5, 21) gives `fe fe 04 53 05 15 fa` (the capture TX).
- GetServoDataJointLimits: joints 1 and 6 are accepted; 0 and 7 are refused. Any address is
  accepted, including 3, 25 and 99.
- SetServoDataFrame: set(5, 21, 25) gives `fe fe 05 52 05 15 19 fa` (the capture TX).
- SetServoDataJointLimits: joints 1 and 6 are accepted; 0 and 7 are refused.
- SetServoDataAddresses: 21, 22, 23, 24, 26 and 27 are accepted; 0, 3, 20, 25, 28 and 255 are refused.
- SetServoDataValueLimits: for register 21, 0 and 254 are accepted and 255 is refused. For 26 and
  27, 16 is accepted and 17 is refused.
- Use EXPECT for the refusals. Add a follow-up prompt to the AI header.

## test/test_decode.cpp: decode_ack on the new replies
- ServoDataReadReply: `fe fe 03 53 0f fa` → FOUND, 15, consumed 6.
- ServoDataNoAnswerIs255: `fe fe 03 53 ff fa` → FOUND, 255. The protocol passes it on, and the
  driver treats it as no answer.
- ServoDataWriteAck: `fe fe 03 52 01 fa` → FOUND, 1.
- ServoDataBehindServoBus: the j1_r21 RX from the capture → FOUND, 15, consumed is the whole buffer.
- ServoDataReadIsNotWriteAck: a 0x53 reply searched as SET_SERVO_DATA → NOT_FOUND, rejected 1.
- ServoDataEveryCutPosition: every prefix of the reply gives NEED_MORE_DATA, and the whole reply gives FOUND.
- Add a follow-up prompt to the AI header.

## test/test_recorded_servo_data.cpp (new, modelled on test_recorded_gripper.cpp)
- It loads the latest `frames_servo_data_*.txt`, and skips if there is none.
- CaptureLoads: 46 sections.
- TxMatchesEncoder: every 0x53 TX is rebuilt from the joint and address in its section name, and
  the 0x52 TX from j5, r21 and the value in its name.
- ReadValueMatchesResult: `decode_ack(rx, GET_SERVO_DATA)` equals RESULT for every read section
  (including the 255).
- WriteIsAcked: the set section decodes the SET_SERVO_DATA ack as 1.
- ReplayInTheRealBursts: feeding the bytes burst by burst finds exactly one reply per section.
- Add it to the foreach in CMakeLists.txt.

## Verification
`make format && make format-check && make build && make test`, with positronic_protocol all green.
