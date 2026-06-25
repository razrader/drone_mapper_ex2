**TAU \- Advanced Topics in Programming, Semester B 2026**

**Assignment 1 \- v2**

**Note that the draft period ended: commenting on the document is closed. All questions on the assignment should be submitted in the relevant forum in the course site\! Changes in the doc, if any, would be highlighted in the document and a proper message will be shared via the course site. Note: if a change creates more work for you (e.g. you already implemented things differently), please raise the issue in the assignment forum before rushing to change your code\!**

**Submission deadline: May-~~17th~~ 20th, 23:30.**  
**Note: here are the [Submission Instructions](https://docs.google.com/document/d/1xf0hD8WoCHYnih22YCF7LluxYjDLn_yWpcL-YEl8EjQ) \- please make sure to follow them\!**

**Assignment 1 \- Requirements and Guidelines**

You are required to implement a program that simulates a drone mapper.

In this first assignment the requirements are a bit open, you will have to select your API, class design and input file format. Note that in the next assignments a common API and file formats will be dictated and you will have to refactor your code accordingly.

**Drone Mapper**

The Drone Mapper is a drone designed for mapping 3D buildings, by flying inside and scanning the surroundings. In this exercise you are required to implement the SW parts of it.

The Drone Mapper operates as follows:

* The drone starts at a certain location {X, Y, Height}, indicating the center of the drone and an initial XY-Angle which is zero by default (0 \= “east” on the X axis, 90 \= “south” on Y axis, 180 \= “west” on the X axis, 270 \= “north” on the Y axis).

* The drone moves through the 3D space to map its surroundings.

* The drone has an internal ‘Position Sensor’ that provides its exact center position, in terms of {X, Y, Height and XY-Angle}.

* The drone has an internal ‘Lidar Sensor’ that provides information about elements (walls, ceiling, floor, obstacles) in the direction it points to, within the field of view (FOV) given in the configuration below.

* The drone movement driver has the commands: ‘Rotate \<Left/Right\> by \<angle\>’, ‘Advance \<distance amount\>’ and ‘Elevate \<distance amount\>’. Note that angle and distance amount can be positive or negative.

* The drone should manage the mapping mission autonomously, stopping when the entire mapping is complete and it’s back in its initial position where it started.

* The output of the mapping is a sparse 3D matrix, with an API for allowing inspection for any {X, Y, Height}, resulting with: 0 if this position is empty, 1 if it is occupied, \-1 if it is not mapped because it couldn’t be mapped and \-2 if it is not mapped because it’s not within the required mapping boundaries.

* There is an initial configuration, specifying the drone’s capabilities, which includes:

  * The minimal dimension it can pass through, to avoid attempts to enter overly narrow entries (in terms of width, length and height). In Exercise 1, you may assume that the drone is a perfect sphere.

  * Max movement per request, for: Rotate (angle), Advance and Elevate (distance).

  * Lidar capabilities: The lidar always emits one beam directly along the center of its field of view (FOV). This central beam is referred to as “Circle 0”. In addition, the lidar emits additional beams from the same origin, pointing towards outer circles. The lidar configuration defines:

    * Z-min: The minimum operational distance from the lidar (e.g., 20 cm), below this distance the beams can identify objects, but cannot accurately measure their distance from the lidar.

    * Z-max: The maximum operational distance from the lidar (e.g., 120 cm). Beyond this range, the lidar cannot identify objects.

    * D: The spacing between consecutive circles of beams at distance Z-min (e.g. 2.5 cm \= “Circle 1” radius is 2.5 cm, “Circle 2” radius is 5 cm, etc., when measured 20 cm from the lidar). Each outer circle has 4 times the amount of beams than the previous one. The beams in each circle are evenly spread around the circle’s circumference and aligned with the lidar’s elevation angle, ensuring symmetric coverage.

    * FOVC: number of beam circles (e.g.: 1 \= there is only one single central beam. 5 \= there are 5 circles, indexed 0 to 4, with a total of 341 beams).

  It’s important to note that the lidar beams may have blind spots, areas that fall in the gaps between adjacent beams will not be detected by the lidar. It’s your responsibility to make sure that you do not ignore such areas unless their size is below the required resolution, as set by the mission configuration.

* There is an additional configuration, specific for the mission, which includes:

  * The mapping boundaries, in terms of:

    * bounded rectangle, in terms of: min X, max X, min Y, max Y.

    * max and min height.

  * The initial position of the drone, in terms of {X, Y, Height} indicating the center of the drone, and an initial XY-Angle. If angle is not given assume 0 (“east”).

  * The required resolution of the result mapping, in terms of the number of decimal places after the dot, for X and Y and separately for Height.

    NOTE: In Ex1 you may assume that there is a certain single supported resolution. Any requested mapping resolution that is not the one supported may yield an error. The supported resolution can be the resolution of the map provided to the simulation (and from there to the MockLidar). 

  * Recharging positions, given as a set of {X, Y, Height}, the set may be empty.

* All units shall be based on Strong Types, as explained below.

Your project shall create mock sensors and engine driver, to allow simulating the drone’s algorithms in a SW only environment.

**Lidar Scan Results**

The results of each lidar scan is a data structure that includes, for each beam that hits an object within the scan range: The 3D-angle of the hitting beam (azimuth) and the distance to the detected object. If the detection distance is below Z-min, the distance value returned for this beam is 0, indicating a hit that is too close to be measured accurately.

The data structure size cannot exceed the number of beams.

The data structure size can be zero, if no beam detected any object in its direction, up to Z-max distance. Note that there still may be objects in blind spots between beams within this distance. NOTE: In Ex1 you may assume and implement a lidar that returns info on all beams.

**Input**

The program should get as an input:

1. A text file for the drone’s capabilities.

2. A text file for the specific mission. In exercise 1 this will NOT include recharging positions and you should assume that the drone has infinite battery.

3. A text or binary file for simulating the map of the building to be mapped by the drone. This map is not visible to the drone and serves ONLY to allow the Lidar mock sensor to provide information about the building.

It is your responsibility in exercise 1 to decide about the formats of the files.

**Output**

The program should generate an output file in the same format as the file provided for mapping the building. Then it should compare the two files and give a score for the mapping, between 0 and 100\. Note that there can be cases where the score cannot reach 100, if there are parts of the building which the drone cannot access.

It is your responsibility in exercise 1 to decide about the score formula.

**Flow**

The program is in fact a simulator for the drone algorithm.  
When it starts it shall load the input files provided, then initialize the drone with:

- Lidar Sensor interface (providing actually a Lidar mock, drone is not aware of that)

- Drone Position Sensor interface (again, a mock, again drone is not aware of that)

- Drone Movement Driver interface (yet again a mock, drone is not aware of that either)

- Building Map interface with the API for setting and getting each {X, Y, Height}, with the values {0: empty, 1: occupied, \-1: not mapped, \-2: beyond boundaries}

(Note: it might be that the 3 mocks provided above need to interact between them somehow).

Then there shall be a “main loop” \- while mapping is not complete:

- Ask the drone for a “command” from:  
  * Rotate (Left / Right) \<angle\>  
  * Advance \<distance amount\>  
  * Elevate \<distance amount\>  
  * Scan \<X-Y angle in reference to current direction, height angle\>  
    * The default angle for X-Y if not provided is the drone direction  
    * The default height angle if not provided is zero  
  * Get Location  
  * Finished \- Note: in Ex1 you can report “Finished” when you completed the mapping, no need to return to the starting position\!  
- Drone can get and set values into the provided Building Map interface. Note that the values retrieved from the map are based ONLY on values provided previously by the drone and are NEVER based on the mapping provided to the simulation as an input.

When the loop finishes, the program shall write the Building Map info into file, compare it with the simulation building info file and print to screen the score of this run.

**Algorithm**

You should implement the drone algorithm. In Ex1 it is OK if the algorithm is not optimized, but it should still aim for completing the mapping successfully based on algorithms such as BFS or DFS etc. All decisions must be deterministic (without any randomness).  
The algorithm shall never cause the drone to collide into elements (this would end the simulation with a proper failure notice).

**Error Handling**

You should reasonably handle any error:

- The program shall not crash, ever.

- You should better recover from input file errors if possible, by getting a reasonable default decision to replace missing or bad values. You should write a short description of all recovered errors found in the input files, into input\_errors.txt file. Create this file only if there are errors.

- In case there is an unrecoverable error, a message should be printed to screen before the program finishes. No need for input\_errors.txt file in this case.

- You should not end the program using the “exit” function or similar functions, even in error cases. The program shall end by finishing main, in all scenarios.

**Running the Program**  
	drone\_mapper \[\<input\_output\_files\_path\>\]

If the argument \<input\_output\_files\_path\> is missing then the path to use would be the current working directory.

The program will search in the \<input\_output\_files\_path\> for three files:

- drone\_config.txt  
- mission\_config.txt  
- map\_input.txt

The program will create an output file (overwrite if already exists):

-  map\_output.txt

It is your responsibility in exercise 1 to decide about the formats of the files.

Read also the [additional submission instructions](https://docs.google.com/document/d/1xf0hD8WoCHYnih22YCF7LluxYjDLn_yWpcL-YEl8EjQ) which are part of the requirements\!

**Strong Types**  
In input and output files: angles are in degrees (0-360), distance/length values are in cm.  
In code: all values and APIs shall use the [mp-unit library](https://mpusz.github.io/mp-units), with the use of:  
    using si::unit\_symbols::m;   // meters  
    using si::unit\_symbols::cm;  // centimeters  
    using si::unit\_symbols::deg; // degrees  
Code example: [https://godbolt.org/z/hr6srz88M](https://godbolt.org/z/hr6srz88M)  

**Additional required documents (MANDATORY \- part of the assignment grade\!):**  
Add a short high level design document ([HLD](https://en.wikipedia.org/wiki/High-level_design)) as a PDF file, containing:

- A UML **class diagram** of your design.  
- A UML **sequence diagram** of the main flow of your program (only main flow).  
- Explanations of your design considerations and alternatives.  
- Explanations of your testing approach.

**Bonuses**  
You may be entitled for bonus points for interesting implementation.  
NOTE that implementing a smart algorithm will not be entitled for a bonus, as this would be part of your next assignments.   
But, the following may be entitled for a bonus:

- adding logging, configuration file or other additions that are not in the requirements.  
- having automatic testing, based on GTest for example.  
- adding visual simulation (do not make it mandatory to run the program with the visual simulation, you may base the visual simulation on the input and output files as an external utility, it can be written in C++ or in another language).

**BONUSES IMPORTANT NOTE:** In order to get a bonus for any addition, you MUST add to your submission, inside the main directory, a *bonus.txt* file that will include a listed description of the additions for which you request for a bonus and how to check them.

cont’ next page

**FAQ**

**Q:**  
**Can we use AI when working on the assignments?**

A:  
You may (and even should) use GenAI tools, but remember that the responsibility for meeting the requirements and submitting working code is on you. Moreover, you are required to be able to explain any part of the code that you submit, this will be checked in short zoom meetings set with students separately, after your submission. You must read carefully and understand any piece of code that you integrate into your submission and be able to fully explain it.

**Q:**  
**How does the FOV and effective range affect the lidar scan results?**

A:  
The Lidar cannot detect objects beyond its effective range or outside the FOV angle.  
Below is a 2D diagram of the lidar scan view.  
In the diagram there are two sections of the brown wall that are not detected: the top section is not detected since it’s beyond the effective range of the lidar, the bottom section is not detected since it’s outside of the lidar FOV.  
To imagine the actual 3D view, assume we rotate the orange triangle to create a cone, everything that is within the cone’s limits and the effective range would be detected.  
Note that the reported distance per each ‘cell’ of the wall in front of the lidar will be different, according to the actual distance from the lidar.  
![][image1]

cont’ next page  
**Q:**  
**Is it guaranteed that the lidar will detect all objects within its effective range?**

A:  
No. The lidar has “blind spots” between beams. For short distances these blind spots might be very small (and thus negligent, in terms of the required mapping resolution) but it might be that at a certain range which is still within the effective range of the lidar, there would be blind spots that will require getting closer or changing the lidar azimuth for further scanning.

**Q:**  
**Let’s assume that we mapped two “cells” (based on the required mapping resolution) as occupied, and there is a single cell between them which is in a blind spot. Can we interpolate and assume it’s also occupied?**

A:  
No. You should actively map all “cells” in the required mapping resolution.

**Q:**  
**Let’s assume that we mapped two “cells” (based on the required mapping resolution) as empty, and there is a single cell between them which is in a blind spot. Can we interpolate and assume it’s also empty?**

A:  
No. You should actively map all “cells” in the required mapping resolution.

**Q:**  
**Assume there is an object in front of a lidar beam, and another object in the background, hidden behind the object that is in front. Would the object that is hidden behind be detected by the lidar?**

A:  
Each lidar beam can only identify one object, thus only the front object will be detected. If the front object is smaller than the one behind, it might be that another beam will detect parts of the object that is in the background.

[image1]: <data:image/png;base64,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>