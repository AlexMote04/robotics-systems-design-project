# Customer questions

## Customer requirements statement

"Develop a robot which can autonomously retrieve coloured objects from the environment and place them in matching coloured storage bins located at the starting point."

## Constraints

- Leo Rover Developer Kit; Elephant Robotics myCobot 280 Pi arm (6 DOF, 250 g payload, 280 mm reach, 12 V / 5 A).
- Compute: Intel NUC, Jetson Orin Nano, plus the rover's and arm's Raspberry Pis. ROS 2 Jazzy on Ubuntu 24.04.
- Evaluated against our own requirements at the end of semester 2 (traffic-light analysis in the technical evaluation video).
- DRA sem 1 wk 7, PDR wk 11, FDR sem 2 wk 7, demo sem 2 wks 11–12.
- Customer questions: week 4 and 5 labs and the Teams channel.

---

## Answered (1-1 with Simon)

### Task and success

**Must the robot lift and carry the objects, or may it push them?**
> Must grab.

**What counts as success?**
> Any success is some success. Full success is every object collected and in its bin; anything less is still some level of success.

**What matters most: speed, reliability, or number of objects?**
> Getting as many objects as possible into the correct bin. Don't focus on extra or bonus features.

**May the robot carry several objects at once, or must it return after each?**
> One or more at a time; it doesn't matter for the grade.

**Is collection order fixed?**
> No.

**Must the robot detect that it has finished and stop by itself?**
> Ideally, yes.

**How bad is an object in the wrong bin compared with one left behind?**
> Never had that scenario.

**Where are the bins?**
> At the starting space. Somewhere in the lab; to verify next lab session.

**Do bin colours match the objects?**
> Similar but not exact. Colour classification must tolerate the difference.

**Size and shape of the bins?**
> Not yet known; check next lab session.

### Time and battery

**Is there a time limit?**
> 20 minutes to complete the objectives, which can include multiple runs.

**Can the battery be charged or swapped during the demo?**
> No. It is fully charged at the start; it must last as long as needed within the 20 minutes.

### Objects and demo setup

**Can we have sample objects?**
> Yes, we saw these in the previous lab session.

**Which objects are used in the demo, and who places them?**
> We bring the robot and the bag of objects and say which objects we want to be assessed on. The assessors place three of them in the arena, of our choosing, in different colours.

**How many objects are in the environment?**
> Three, of our choosing, different colours.

**Where are the objects placed?**
> On a ledge level with the top of the Leo Rover. Never on the ground.
> Objects sit on a pedestal. The assessors don't know the pedestals' exact dimensions.

**Are there decoys?**
> No.

**Where are we during the run? May we control the robot from a laptop?**
> We stay outside the netted arena. Controlling the robot from a computer during a run counts as not autonomous and is marked down.

### Environment

**Where does the robot operate?**
> The netted area in the lab, with boundary boards around the outside.

**What is the floor like?**
> Flat.

**Are there obstacles? Does anything change during a run?**
> Yes, there are obstacles, on the floor (nothing hanging), roughly the height of the robot. The environment is static.

**Is the layout known in advance?**
> No, and it differs for each team. We can practise in the netted area but won't know the demo layout.

**What is the lighting like?**
> See the room.

### Off-board computing and practice

**Is there Wi-Fi in the demo area?**
> Yes.

**May computation run off board?**
> Yes.

**When can we practise with the robot in the arena?**
> Whenever we want, during lab sessions.

**What made other teams fail?**
> Mostly lack of integration: subsystems worked alone but not once connected.

### Hardware and software

**Can we add parts or buy extra hardware?**
> We may 3D-print payload sleds; all the hardware won't fit on the robot without one. No additional hardware unless there is a good case for it; negotiate with Paige.

**Only 3D printing for parts?**
> No. Other methods (e.g. laser cutting) are fine if justified.

**Can we use additional power sources?**
> We need a way to power everything. Propose one solution and show we've thought about powering every part. They will then give one solution everyone uses next semester.

**Which gripper does the arm come with?**
> See the kit box.

**May we use open-source software?**
> Yes, any.

**Will all teams get the same answers?**
> They will try to.

---

## Still to ask

★ marks the ones with the biggest effect on the design.

★ **Starting point:** how is it marked, and does the robot start in the same place and direction each run?

★ **Wi-Fi:** is it shared with other teams (bandwidth, interference)? Off-board compute is allowed, so how reliable must the link be?

**Verification:** what evidence do you accept that a requirement is met? Is simulation acceptable for some?

**Changing requirements:** if testing shows one is unrealistic, can we change it after the DRA (e.g. at the PDR)?
