**Submission Guidelines \- Advanced Topics \- 2026B**

1. Your submission should compile on linux with gcc 11.4 or above, with the flags:

   g++ \-std=c++20 \-Wall \-Wextra \-Werror \-pedantic 

2. You should add a Makefile or a CMake file in your submission that builds your project properly.

3. Please make sure that your submission does not contain any binary files (except for the map input files, if you use a binary format for that, you should of course submit these files as requested in the exercise).

4. Please make sure that when you run your program:  
   	drone\_mapper \[\<input\_output\_files\_path\>\]

   the output will be written to the same path as the input files, with a file named: map\_output.txt  *(note: old version was: ~~output\_map.txt~~ please use the new name)*

5. Add to your submission **three folders** for three different sets of input files, put the associated output file that you got in your run under a nested folder named “original\_output” inside each of these three folders, so your output will not be overridden when we run the program. Please try to use the different set of input files for presenting a few different scenarios (for example: a building with inaccessible parts, complicated boundaries’ polygon, etc.).

6. You are only allowed to use standard c++ libraries for this assignment. In case you want to use any external library you should get a written approval in the forum (submit a question for any external library you wish to use).

   If you received an approval for using a specific external library, you should add a detailed explanation of usage of that library. If the library is used for the main code, add the explanation in the readme file. If it is used for a bonus, add the explanation in the bonus.txt file.

7. You must add a readme file that should include the names and IDs of the contributors of this assignment. In this file, you should also have a short description of the format of your inputs and outputs.

8. Please add The High Level Design (HLD) document as a pdf document into your submission, in the main folder of the submission.

9. If you want to ask for a bonus for any addition that may deserve a bonus, please add bonus.txt file and list in that file what you have done to request for bonus, point to actual files and line numbers if relevant.

10. Compress all of your submission files into a zip file named ID1\_ID2.zip

