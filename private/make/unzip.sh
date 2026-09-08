#!/bin/bash
# Please note: Only use UNIX end-of-line style in this script (LF instead of CR+LF)

# home dir: ordinarily */private/make
HOME_DIR=$(realpath $(dirname "$0"))
echo $HOME_DIR

# root dir: ordinarily */private
ROOT_DIR=$(realpath $HOME_DIR/..)
echo $ROOT_DIR

# -------------------------------------------------------------------------------------------------
# if a dependevies.zip exists unzip it
# -------------------------------------------------------------------------------------------------
FILE="$ROOT_DIR/generated/dependencies.zip"
if [ -f $FILE ]; then
   echo File $FILE exists
   unzip -uo $FILE -d $ROOT_DIR/
fi