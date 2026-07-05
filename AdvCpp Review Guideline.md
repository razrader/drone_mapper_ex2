**Program execution**

1. The program “happy flow” should run to completion with no errors on all default provided scenarios.

2. The program should run to completion with default scenarios provided from a different path.

3. The program should run to completion with minor valid changes to input / config files.

4. The program should exit gracefully upon invalid config / input files.

5. The program should finish in reasonable time for all cases.

**Code review**

1. Project structure should be coherent, with a clear separation of responsibilities between different classes and components.

2. Avoid unnecessary \#includes directives. The project should have a reasonable DAG (Directed Acyclic Graph) of \#includes.

3. Classes should retain const-correctness, maximize encapsulation (private over public where possible), and should be lean. Implementation relevant to the class, but not requiring access to class data and routines should be extracted (e.g. to an anonymous namespace in the class implementation file).

4. Correct memory management: avoid using \`new\` and \`delete\` where possible, and avoid C-like \`malloc\` and \`free\` entirely. A class allocating dynamic memory should abide by the rule of 3\.

5. General good coding practices: 

   1. No “magic numbers”

   2. Avoid expensive recomputations

   3. Correct use of reference / const / const-ref parameters in functions

   4. Correct use of C++ std containers and smart pointers (if learned)

   5. Functions should in general be short and abide by the single responsibility principle

6. HLD and design docs should match the design of the code.

7. Program execution instructions in the readme file should match what is required to build / run the program.

8. Remember to provide a bonus.txt file if applicable.

**Note:** instructions regarding frontal design review will be published at a later date.